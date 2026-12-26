"""Keep the XT native SDK and its potentially blocking shutdown out of the controller."""
import faulthandler
import multiprocessing as mp
from pathlib import Path
import signal
import threading
import time


def _receive(pipe, stop, ip, log_dir, timeout_s):
    # The console owner coordinates shutdown, including repeated Ctrl+C.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    from capture_sync import QpcClock
    from xt_m60 import M60Adapter

    # SDK event and frame callbacks can run on different native threads.
    lock = threading.Lock()

    def send(kind, payload):
        with lock:
            pipe.send((kind, payload))

    adapter = None
    try:
        clock = QpcClock()
        adapter = M60Adapter(ip, lambda frame: send('frame', frame), clock.ns,
                             on_event=lambda event: send('event', event), log_dir=log_dir)
        adapter.start(timeout_s=timeout_s)
        send('ready', adapter.metadata)
        while not stop.poll(0.05) and mp.parent_process().is_alive():
            if adapter.error:
                raise RuntimeError(adapter.error)
    except Exception as error:
        send('error', f'{type(error).__name__}: {error}')
    finally:
        if adapter is not None:
            # The watchdog writes native-call locations even when the SDK holds the GIL.
            trace = None
            try:
                trace = (Path(log_dir) / 'shutdown.log').open('x', encoding='utf-8')
                print('Closing M60', flush=True, file=trace)
                faulthandler.dump_traceback_later(3, file=trace)
            except OSError:
                pass
            try:
                adapter.close()
                if trace is not None:
                    print('M60 closed', flush=True, file=trace)
            finally:
                if trace is not None:
                    faulthandler.cancel_dump_traceback_later()
                    trace.close()
            if adapter.error:
                send('error', adapter.error)
            send('closed', adapter.metadata)
        pipe.close()


class IsolatedM60:
    """The parent owns persistent files. Only the SDK process may be terminated."""
    def __init__(self, ip, on_frame, clock_ns, *, on_event, log_dir, worker=_receive, close_timeout=5,
                 check_interrupt=None):
        self.ip, self.log_dir = ip, log_dir
        self.on_frame, self.on_event = on_frame, on_event
        self.worker, self.close_timeout = worker, close_timeout
        self.check_interrupt = check_interrupt
        self.metadata = {}
        self.error = None
        self.process = None
        self.ready = threading.Event()
        self.closed = False

    def _read(self, pipe):
        try:
            with pipe:
                while True:
                    kind, payload = pipe.recv()
                    if kind == 'frame':
                        self.on_frame(payload)
                    elif kind == 'event':
                        self.on_event(payload)
                    elif kind == 'error':
                        self.error = payload
                        self.ready.set()
                    elif kind in ('ready', 'closed'):
                        self.metadata = payload
                        self.closed = kind == 'closed'
                        self.ready.set()
        except EOFError:
            if not self.closed and not self.error:
                self.error = 'SDK process exited before shutdown acknowledgement'
        except Exception as error:
            self.error = f'SDK pipe: {error}'
        finally:
            self.ready.set()

    def start(self, timeout_s):
        ctx = mp.get_context('spawn')
        # EOF requests stop without taking a lock owned by a possibly crashed SDK.
        stop_reader, self.stop = ctx.Pipe(duplex=False)
        reader, writer = ctx.Pipe(duplex=False)
        process = ctx.Process(target=self.worker, args=(writer, stop_reader, self.ip, self.log_dir, timeout_s),
                              name='XT-M60', daemon=True)
        try:
            process.start()
        except BaseException:
            reader.close()
            self.stop.close()
            raise
        finally:
            writer.close()
            stop_reader.close()
        self.process = process
        self.thread = threading.Thread(target=self._read, args=(reader,), name='lidar-reader', daemon=True)
        self.thread.start()
        deadline = time.monotonic() + timeout_s + 5
        while not self.ready.wait(0.05):
            if self.check_interrupt:
                self.check_interrupt()
            if time.monotonic() >= deadline:
                raise TimeoutError('M60 SDK startup timed out')
        if self.error:
            raise RuntimeError(self.error)

    def close(self):
        process = self.process
        if process is None:
            return
        self.process = None
        self.stop.close()
        process.join(self.close_timeout)
        timed_out = process.is_alive()
        if timed_out:
            process.terminate()
            process.join(2)
        self.thread.join(2)
        if timed_out:
            raise TimeoutError(f'SDK shutdown exceeded {self.close_timeout:g}s; terminated isolated receiver')
        if self.thread.is_alive() or process.exitcode or not self.closed or self.error:
            raise RuntimeError(f'SDK receiver exit {process.exitcode}: {self.error or "incomplete shutdown"}')
