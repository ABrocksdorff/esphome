import esphome.codegen as cg
from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # gcodestreamer.h declares an AsyncServer and AsyncClient pointer, and the
    # socket-based AsyncClient/AsyncServer implementations only compile when a
    # socket backend is chosen. The api test does the same thing; here it is
    # needed only so the component sources link in the unit-test binary.
    async def to_code_testing(config):
        cg.add_define("USE_SOCKET_IMPL_BSD_SOCKETS")

    manifest.to_code = to_code_testing
