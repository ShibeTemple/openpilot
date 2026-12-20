"""Bradley Connect: the xattr on a segment folder that says the user's server holds everything it wants from it.

Set by the sync daemon (openpilot/starpilot/bradley/connect/daemon.py) from the server's own list; read by the deleter
(deleter.py), which removes these first when space runs out. Dependency-free so both can import it.
"""
SYNCED_ATTR_NAME = 'user.bradley_synced'
SYNCED_ATTR_VALUE = b'1'
