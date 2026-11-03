"""Match PlatformIO 19.5's ST-LINK arguments to the pinned OpenOCD driver.

PlatformIO selects hla_swd, but OpenOCD 3.1200.7's interface/stlink.cfg uses
the native st-link adapter driver. Select its current SWD transport name.
Only the project's in-memory board configuration is changed; installed tools
and other projects are untouched.
"""


def native_stlink_arguments(arguments):
    return [
        'transport select swd' if arg in (
            'transport select hla_swd', 'transport select dapdirect_swd') else arg
        for arg in arguments
    ]


Import('env')
board = env.BoardConfig()
stlink_server = board.get('debug.tools', {}).get('stlink', {}).get('server')
if not stlink_server or not stlink_server.get('arguments'):
    raise RuntimeError('ST-LINK server configuration was not found for this board.')
stlink_server['arguments'] = native_stlink_arguments(stlink_server['arguments'])
