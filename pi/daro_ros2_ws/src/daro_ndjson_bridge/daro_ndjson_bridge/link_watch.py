"""Decide when the serial port must be reopened because only garbage arrives."""


class LinkWatch:
    """
    Spot a serial link that delivers plenty of bytes but no readable message.

    The CP2102 USB chip on the ESP32 board sometimes runs at the wrong speed after the
    port is opened, and stays that way until the port is opened again. A quiet link is
    not a reason to reopen: the ESP32 may simply be off or restarting.
    """

    def __init__(self, garbage_s=3.0, min_bytes=1500, fast_tries=10, slow_retry_s=15.0):
        """Set how long and how much garbage is too much, and how fast to retry."""
        self.garbage_s = garbage_s
        self.min_bytes = min_bytes
        self.fast_tries = fast_tries
        self.slow_retry_s = slow_retry_s
        self.tries = 0
        self._since = None
        self._bytes = 0

    def opened(self, now):
        """Start judging a freshly opened port."""
        self._since = now
        self._bytes = 0

    def received(self, count):
        """Count raw bytes from the port."""
        self._bytes += count

    def good(self, now):
        """Note a readable message; return how many reopenings it took to get here."""
        tries, self.tries = self.tries, 0
        self.opened(now)
        return tries

    def should_reopen(self, now):
        """Return True when the port should be reopened now."""
        if self._since is None:
            return False
        wait = self.garbage_s if self.tries < self.fast_tries else self.slow_retry_s
        if now - self._since < wait:
            return False
        if self._bytes < self.min_bytes:
            self.opened(now)  # quiet, not garbled: judge the next stretch on its own
            return False
        self.tries += 1
        return True
