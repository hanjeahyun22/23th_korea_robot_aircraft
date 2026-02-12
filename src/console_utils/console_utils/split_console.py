# ~/utils/split_console.py
import sys, shutil, threading, time, signal, datetime
CSI = "\x1b["

def _w(s): sys.stdout.write(s)
def _f():  sys.stdout.flush()
def _mv(r,c): _w(f"{CSI}{r};{c}H")
def _clr_line(): _w(f"{CSI}2K")
def _clr_all():  _w(f"{CSI}2J")
def _hide(): _w(f"{CSI}?25l")
def _show(): _w(f"{CSI}?25h")
def _set_scroll(t,b): _w(f"{CSI}{t};{b}r")
def _reset_scroll():  _w(f"{CSI}r")

def _isatty():
    try: return sys.stdout.isatty()
    except Exception: return False

class SplitConsole:
    """
    상단 고정 상태판 + 하단 스크롤 로그 + 스냅샷 기록.
    모든 메서드는 TTY가 아닐 때(로그 파일/리다이렉트) 안전하게 no-op 또는 print로 폴백합니다.
    """
    def __init__(self, header_rows=6, title="Status"):
        self.header_rows = max(3, int(header_rows))
        self.title = title
        self.data = {}
        self._lock = threading.Lock()
        self._rows, self._cols = self._tsize()
        self._running = False
        self._last_kv = None
        self._last_snap_t = 0.0
        self._enabled = _isatty()

    # ---- 컨텍스트 매니저 지원 ----
    def __enter__(self):
        self.enter(); return self
    def __exit__(self, exc_type, exc, tb):
        self.exit()

    # ---- 퍼블릭 API ----
    def enter(self):
        if not self._enabled or self._running: return
        self._rows, self._cols = self._tsize()
        self._running = True
        _hide(); _clr_all(); _mv(1,1)
        _reset_scroll()
        self._draw_header()
        _set_scroll(self.header_rows+1, self._rows)
        _mv(self._rows,1); _f()
        try: signal.signal(signal.SIGWINCH, self._on_resize)
        except Exception: pass

    def exit(self):
        if not self._enabled: return
        self._running = False
        _reset_scroll(); _show(); _w("\n"); _f()

    def set(self, **kwargs):
        with self._lock:
            self.data.update(kwargs)

    def update_header(self):
        if not (self._enabled and self._running): return
        with self._lock:
            kv = sorted(self.data.items())
        _reset_scroll()
        self._draw_header(kv)
        _set_scroll(self.header_rows+1, self._rows)
        _mv(self._rows,1); _f()

    def snapshot(self, kv: dict=None, force: bool=False, min_period: float=0.5):
        """
        하단 스크롤 영역에 현재 상태 1줄 기록.
        - min_period: 마지막 기록 이후 최소 간격(초)
        """
        now = time.time()
        cur = self._cur(kv)
        if not force:
            if self._last_kv == cur and (now - self._last_snap_t) < min_period:
                return
        self._last_kv, self._last_snap_t = cur, now
        line = self._format_line(cur)
        self._print_to_scroll(line)

    def snapshot_on_change(self, key_delta: dict=None, min_period: float=0.5):
        """
        변화가 있을 때만 스냅샷 기록.
        key_delta: {키: 판정함수(prev, cur)->bool}
        """
        now = time.time()
        cur = self._cur()
        changed = False
        if self._last_kv is None:
            changed = True
        elif key_delta:
            for k, fn in key_delta.items():
                pv, cv = self._last_kv.get(k), cur.get(k)
                try:
                    if fn(pv, cv): changed = True; break
                except Exception: pass
        else:
            changed = (self._last_kv != cur)

        if changed and (now - self._last_snap_t) >= min_period:
            self._last_kv, self._last_snap_t = cur, now
            self._print_to_scroll(self._format_line(cur))

    # ---- 내부 유틸 ----
    def _cur(self, kv=None):
        if kv is None:
            with self._lock:
                return dict(self.data)
        return dict(kv)

    def _format_line(self, kv):
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        parts = [f"[{ts}]"] + [f"{k}={v}" for k,v in sorted(kv.items())]
        return " ".join(parts)

    def _print_to_scroll(self, text):
        if not self._enabled:
            print(text); return
        _set_scroll(self.header_rows+1, self._rows)
        _mv(self._rows,1); _w(text[:self._cols] + "\n"); _f()

    def _on_resize(self, *_):
        if not self._enabled: return
        self._rows, self._cols = self._tsize()
        _reset_scroll(); self._draw_header()
        _set_scroll(self.header_rows+1, self._rows)
        _mv(self._rows,1); _f()

    def _draw_header(self, kv=None):
        if not self._enabled: return
        _mv(1,1); _clr_line(); _w(f"# {self.title}".ljust(self._cols))
        _mv(2,1); _clr_line(); _w("-"*min(self._cols, 80))
        row = 3
        if kv:
            for k,v in kv:
                if row > self.header_rows: break
                _mv(row,1); _clr_line(); _w(f"{k:>14}: {v}"[:self._cols]); row += 1
        while row <= self.header_rows:
            _mv(row,1); _clr_line(); row += 1

    def _tsize(self):
        sz = shutil.get_terminal_size(fallback=(80,24))
        return sz.lines, sz.columns
