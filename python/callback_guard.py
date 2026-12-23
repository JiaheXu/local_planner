"""Keep local_planner ROS processes serving after a callback error.

Same contract as XPolicy's ``real_world/robots/astribot_s1/action_guard.py``;
this package runs on the Orin without XPolicy, so it keeps its own copy.

rclpy re-raises a callback exception from ``spin``/``spin_once`` and the
process exits. Here an action callback error is answered instead (goal check:
reject; cancel: reject; after acceptance or in execute: abort with
``success=False`` and the error in ``message``). Any other callback error is
logged; ``on_error`` lets the planner stop the base and end its goal with the
error, and the process keeps serving.
"""
import functools
import inspect
import threading
import time
import traceback

MAX_ERROR_CHARS = 2000
_REPEAT_LOG_S = 5.


def describe(exc):
    """One-line error text for an action result."""
    text = str(exc).strip()
    text = f'{type(exc).__name__}: {text}' if text else type(exc).__name__
    return text if len(text) <= MAX_ERROR_CHARS else text[:MAX_ERROR_CHARS - 3] + '...'


class ErrorReporter:
    """Log each distinct error with its traceback, then at most every 5 s."""

    def __init__(self, logger, label):
        self.logger, self.label = logger, label
        self._lock = threading.Lock()
        self._seen = {}

    def report(self, exc, what='callback'):
        key = (what, type(exc).__name__, str(exc)[:200])
        now = time.monotonic()
        with self._lock:
            last, count = self._seen.get(key, (None, 0))
            count += 1
            if last is not None and now - last < _REPEAT_LOG_S:
                self._seen[key] = (last, count)
                return
            self._seen[key] = (now, 0)
        repeated = f' (repeated {count - 1} more times)' if count > 1 else ''
        detail = ''.join(traceback.format_exception(type(exc), exc, exc.__traceback__))
        try:
            self.logger.error(f'{self.label}: {what} failed, still serving{repeated}: {describe(exc)}\n{detail}')
        except Exception:  # Logging must never take the server down.
            pass


def _logger(node, name):
    try:
        return node.get_logger().get_child('action_guard')
    except Exception:
        import rclpy.logging
        return rclpy.logging.get_logger(f'action_guard{name}'.replace('/', '.'))


def failure_result(action_type, text):
    result = action_type.Result()
    if hasattr(result, 'success'):
        result.success = False
    for field in ('reason', 'message'):
        if hasattr(result, field) and isinstance(getattr(result, field), str):
            setattr(result, field, text)
    return result


def _same_kind(original, guarded):
    """Keep sync callbacks sync and coroutine callbacks async."""
    if inspect.iscoroutinefunction(original):
        @functools.wraps(original)
        async def run(*args):
            return await guarded(*args, coroutine=True)
    else:
        @functools.wraps(original)
        def run(*args):
            return guarded(*args, coroutine=False)
    run._action_guard = True
    return run


def _guarded_server_class(ActionServer):
    from action_msgs.msg import GoalStatus
    from rclpy.action import CancelResponse, GoalResponse

    class GuardedActionServer(ActionServer):
        """ActionServer whose callbacks answer with an error instead of raising."""

        def __init__(self, node, action_type, action_name, execute_callback, **options):
            self._guard_type = action_type
            self._guard_name = str(action_name)
            self._guard = ErrorReporter(_logger(node, self._guard_name), f'action {self._guard_name}')
            super().__init__(node, action_type, action_name, execute_callback, **options)

        def _failed(self, goal_handle, exc, stage):
            text = f'Action server error in {self._guard_name} ({stage}): {describe(exc)}'
            self._guard.report(exc, stage)
            try:
                if goal_handle.is_active:
                    goal_handle.abort()
            except Exception as abort_error:
                self._guard.report(abort_error, f'{stage} abort')
            return failure_result(self._guard_type, text)

        def register_goal_callback(self, goal_callback):
            if goal_callback is None or getattr(goal_callback, '_action_guard', False):
                return super().register_goal_callback(goal_callback)

            def guarded(request, *, coroutine):
                def rejected(exc):
                    self._guard.report(exc, 'goal check')
                    return GoalResponse.REJECT
                if not coroutine:
                    try:
                        return goal_callback(request)
                    except Exception as exc:
                        return rejected(exc)

                async def run():
                    try:
                        return await goal_callback(request)
                    except Exception as exc:
                        return rejected(exc)
                return run()
            return super().register_goal_callback(_same_kind(goal_callback, guarded))

        def register_cancel_callback(self, cancel_callback):
            if cancel_callback is None or getattr(cancel_callback, '_action_guard', False):
                return super().register_cancel_callback(cancel_callback)

            def guarded(goal_handle, *, coroutine):
                # The cancel could not be forwarded: say so instead of accepting it.
                def rejected(exc):
                    self._guard.report(exc, 'cancel')
                    return CancelResponse.REJECT
                if not coroutine:
                    try:
                        return cancel_callback(goal_handle)
                    except Exception as exc:
                        return rejected(exc)

                async def run():
                    try:
                        return await cancel_callback(goal_handle)
                    except Exception as exc:
                        return rejected(exc)
                return run()
            return super().register_cancel_callback(_same_kind(cancel_callback, guarded))

        def register_handle_accepted_callback(self, handle_accepted_callback):
            if handle_accepted_callback is None or getattr(handle_accepted_callback, '_action_guard', False):
                return super().register_handle_accepted_callback(handle_accepted_callback)

            def finish(goal_handle, exc):
                # Never leave an accepted goal without a result. Only a goal that
                # has not started executing is finished here; a started one is
                # finished by the guarded execute callback.
                if goal_handle.status != GoalStatus.STATUS_ACCEPTED:
                    self._guard.report(exc, 'goal start')
                    return
                error = exc

                def failed(handle):
                    return self._failed(handle, error, 'goal start')
                failed._action_guard = True
                try:
                    goal_handle.execute(failed)
                except Exception as start_error:
                    self._guard.report(start_error, 'goal start abort')

            def guarded(goal_handle, *, coroutine):
                if not coroutine:
                    try:
                        return handle_accepted_callback(goal_handle)
                    except Exception as exc:
                        finish(goal_handle, exc)
                        return None

                async def run():
                    try:
                        return await handle_accepted_callback(goal_handle)
                    except Exception as exc:
                        finish(goal_handle, exc)
                        return None
                return run()
            return super().register_handle_accepted_callback(_same_kind(handle_accepted_callback, guarded))

        def _guard_execute(self, execute_callback):
            if execute_callback is None or getattr(execute_callback, '_action_guard', False):
                return execute_callback

            @functools.wraps(execute_callback)
            async def guarded(goal_handle):
                try:
                    result = execute_callback(goal_handle)
                    if inspect.isawaitable(result):
                        result = await result
                    return result
                except Exception as exc:
                    return self._failed(goal_handle, exc, 'execute')
            guarded._action_guard = True
            return guarded

        def register_execute_callback(self, execute_callback):
            return super().register_execute_callback(self._guard_execute(execute_callback))

        def notify_execute(self, goal_handle, execute_callback):
            return super().notify_execute(goal_handle, self._guard_execute(execute_callback))

    return GuardedActionServer


_SERVERS = {}


def __getattr__(name):
    # Resolve rclpy.action.ActionServer when the server is created, so rclpy is
    # imported lazily and a test double installed there is used unchanged.
    if name == 'GuardedActionServer':
        import rclpy.action
        base = rclpy.action.ActionServer
        if not isinstance(base, type):
            return base
        if base not in _SERVERS:
            _SERVERS[base] = _guarded_server_class(base)
        return _SERVERS[base]
    raise AttributeError(name)


def _stop_exceptions():
    from rclpy.executors import ExternalShutdownException
    return (KeyboardInterrupt, ExternalShutdownException)


def spin_once(spin_once_call, reporter, on_error=None):
    """Run one ``spin_once``; log a callback error and return instead of raising.

    ``on_error(text)`` lets a motion node fail safe (stop, end its goal with the
    error) while the process keeps serving.
    """
    try:
        spin_once_call()
        return True
    except _stop_exceptions():
        raise
    except Exception as exc:
        reporter.report(exc)
        if on_error is not None:
            try:
                on_error(f'{reporter.label} callback error: {describe(exc)}')
            except _stop_exceptions():
                raise
            except Exception as recovery_error:
                reporter.report(recovery_error, 'error recovery')
        time.sleep(.005)  # A callback that fails on every tick cannot busy-loop.
        return False


def spin(executor, logger, label, *, keep_running=lambda: True):
    """``executor.spin()`` that keeps serving after a callback error."""
    reporter = ErrorReporter(logger, label)
    while keep_running() and executor.context.ok():
        spin_once(lambda: executor.spin_once(timeout_sec=.1), reporter)
