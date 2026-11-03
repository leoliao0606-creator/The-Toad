from pathlib import Path
import runpy
import unittest


class FakeEnvironment:
    def __init__(self, arguments):
        self.server = {'arguments': list(arguments)}
        self.board = {'debug.tools': {'stlink': {'server': self.server}}}

    def BoardConfig(self):
        return self.board


class StlinkTransportTests(unittest.TestCase):
    def load(self, args):
        env = FakeEnvironment(args)
        runpy.run_path(str(Path(__file__).resolve().parents[1] / 'tools/stlink_transport.py'),
                       init_globals={'env': env, 'Import': lambda _: None})
        return env.server['arguments']

    def test_replaces_incompatible_transport_and_preserves_target(self):
        old = ['-f', 'interface/stlink.cfg', '-c', 'transport select hla_swd',
               '-f', 'target/stm32h7x.cfg']
        new = self.load(old)
        self.assertEqual(new, ['-f', 'interface/stlink.cfg', '-c',
                               'transport select swd', '-f', 'target/stm32h7x.cfg'])
        self.assertEqual(old[3], 'transport select hla_swd')

    def test_already_correct_transport_is_preserved(self):
        args = ['-c', 'transport select swd', '-c', 'adapter speed 1000']
        self.assertEqual(self.load(args), args)

    def test_normalizes_deprecated_native_alias(self):
        self.assertEqual(self.load(['-c', 'transport select dapdirect_swd']),
                         ['-c', 'transport select swd'])


if __name__ == '__main__':
    unittest.main()
