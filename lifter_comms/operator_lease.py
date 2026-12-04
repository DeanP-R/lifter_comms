"""Monotonic, single-owner lease with server-issued renewal challenges."""
from secrets import token_hex


class OperatorLease:
    duration = .75

    def __init__(self):
        self.session = self.challenge = ''
        self.deadline = self.issued = 0.
        self.snapshot = ('', 0.)

    def active(self, now):
        return bool(self.session) and now < self.deadline

    def arm(self, now):
        self.session = token_hex(16)
        self.challenge = token_hex(16)
        self.issued = now
        self.deadline = now + self.duration
        self.snapshot = (self.session, self.deadline)

    def renew(self, session, challenge, now):
        if not self.active(now) or session != self.session or challenge != self.challenge:
            return False
        # The challenge's issuance time, rather than delayed delivery, bounds renewal.
        self.deadline = self.issued + self.duration
        self.issued = now
        self.challenge = token_hex(16)
        self.snapshot = (self.session, self.deadline)
        return True

    def revoke(self):
        self.snapshot = ('', 0.)
        self.session = self.challenge = ''
