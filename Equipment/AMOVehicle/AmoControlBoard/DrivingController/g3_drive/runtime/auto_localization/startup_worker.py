"""One daemon search worker: startup can exit promptly after a manual seed."""
from concurrent.futures import Future
from threading import Thread


class DaemonWorker:
    def __init__(self):
        self.future, self.closed = None, False

    def submit(self, function, *args, **kwargs):
        if self.closed or (self.future is not None and not self.future.done()):
            raise RuntimeError('startup_search_worker_is_busy_or_closed')
        future = Future()
        self.future = future

        def work():
            if not future.set_running_or_notify_cancel():
                return
            try:
                future.set_result(function(*args, **kwargs))
            except BaseException as error:
                future.set_exception(error)

        Thread(target=work, name='startup_scan_search', daemon=True).start()
        return future

    def shutdown(self, wait=False, cancel_futures=True):
        self.closed = True
        if cancel_futures and self.future is not None:
            self.future.cancel()
