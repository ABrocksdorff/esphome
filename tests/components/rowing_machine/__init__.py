from esphome.core import CORE
from esphome.types import ConfigType
from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    async def to_code_testing(config: ConfigType) -> None:
        # The phase tests attach real entities to the hub, so the domain defines
        # and entity counts have to exist without a configured platform block.
        for platform in ("sensor", "binary_sensor", "text_sensor", "button"):
            CORE.testing_ensure_platform_registered(platform)

    manifest.to_code = to_code_testing
    manifest.dependencies = manifest.dependencies + [
        "sensor",
        "binary_sensor",
        "text_sensor",
        "button",
    ]
