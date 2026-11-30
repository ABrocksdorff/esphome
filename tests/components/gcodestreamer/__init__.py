# This file's presence makes pytest treat this directory as a package named
# "gcodestreamer"; required for cpp unit testing.
import esphome.codegen as cg
from esphome.components import socket as socket_component
from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # gcodestreamer.h holds a TcpClientLink and a TcpListener; both headers and
    # their helper sources compile only when a socket implementation and these
    # helpers are selected.
    async def to_code_testing(config):
        cg.add_define("USE_SOCKET_IMPL_BSD_SOCKETS")
        socket_component.require_tcp_listener()
        # The queue depth and both buffer sizes are compile-time here. 4 matches the
        # capacity the loopback fixtures saturate.
        cg.add_define("GCODSTREAMER_BUFFER_SIZE", 4)

    manifest.to_code = to_code_testing
