"""A process exiting between stat/cmdline reads is not a live identity change."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from process_lifecycle import same_process


def stat(state='S',start='123'):
    fields=[state,'1']+['0']*17+[start]+['0']*5
    return '99 (python3) '+' '.join(fields)


class ExitIdentityRace(unittest.TestCase):
    def test_exit_between_reads_is_not_an_error(self):
        with patch.object(Path,'read_text',side_effect=[stat(),stat('Z')]),patch.object(Path,'read_bytes',return_value=b''):
            self.assertFalse(same_process(99,{'start':'123','args':[b'python3',b'owned',b'']}))

    def test_live_changed_command_line_still_fails_closed(self):
        with patch.object(Path,'read_text',return_value=stat()),patch.object(Path,'read_bytes',return_value=b'other\0'):
            with self.assertRaises(RuntimeError):same_process(99,{'start':'123','args':[b'python3',b'owned',b'']})

    def test_reused_pid_and_disappearance_are_not_killed(self):
        with patch.object(Path,'read_text',return_value=stat(start='124')):
            self.assertFalse(same_process(99,{'start':'123','args':[]}))
        with patch.object(Path,'read_text',side_effect=FileNotFoundError):
            self.assertFalse(same_process(99,{'start':'123','args':[]}))


if __name__=='__main__':unittest.main()
