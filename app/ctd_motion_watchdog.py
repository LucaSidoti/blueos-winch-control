import math
MAX_RUN_S = 600.0
STALL_WINDOW_S = 18.0
STALL_PROGRESS_M = 0.003
class ProgressWatchdog:
    """Fails closed on missing payout, backward travel, or no net progress."""
    def __init__(self, direction, now, payout):
        if not isinstance(payout, (int, float)) or not math.isfinite(payout):
            raise RuntimeError('No finite encoder payout at movement start')
        self.direction = direction
        self.since = now
        self.payout = payout

    def update(self, now, payout):
        if not isinstance(payout, (int, float)) or not math.isfinite(payout):
            raise RuntimeError('Encoder payout unavailable during motion')
        progress = (payout - self.payout) * self.direction
        if progress >= STALL_PROGRESS_M:
            self.since, self.payout = now, payout
        elif now - self.since >= STALL_WINDOW_S:
            raise RuntimeError('Winch progress stalled: less than %.3f m in %.0f s' % (STALL_PROGRESS_M, STALL_WINDOW_S))

