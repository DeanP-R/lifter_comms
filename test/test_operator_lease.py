import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'lifter_comms'))
from operator_lease import OperatorLease


class OperatorLeaseTests(unittest.TestCase):
    def test_delayed_renewal_does_not_extend_from_arrival(self):
        lease = OperatorLease()
        lease.arm(100.)
        owner, challenge = lease.session, lease.challenge
        self.assertTrue(lease.renew(owner, challenge, 100.7))
        self.assertEqual(lease.deadline, 100.75)
        self.assertFalse(lease.active(100.75))
        self.assertFalse(lease.renew(owner, lease.challenge, 100.75))

    def test_duplicate_and_previous_session_rejected(self):
        lease = OperatorLease()
        lease.arm(0.)
        owner, challenge = lease.session, lease.challenge
        self.assertTrue(lease.renew(owner, challenge, .1))
        self.assertFalse(lease.renew(owner, challenge, .2))
        lease.revoke()
        lease.arm(.2)
        self.assertFalse(lease.renew(owner, lease.challenge, .3))
        self.assertFalse(lease.renew(lease.session, '', .3))
        self.assertTrue(lease.renew(lease.session, lease.challenge, .3))
