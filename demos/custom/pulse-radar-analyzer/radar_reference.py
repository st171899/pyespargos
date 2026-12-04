"""Translate the demo's reference-only master into the Pool configuration."""

from espargos import Pool


class ReferenceOnlyRadarPool(Pool):
    @classmethod
    def from_config(cls, config):
        config = dict(config)
        master = config.pop("reference-master")
        boards = dict(config["boards"])
        controller = boards.pop(master)
        return super().from_config(
            {
                **config,
                "boards": boards,
                "reference_controller": controller["host"],
            }
        )

    def configure_monitor(self, config):
        if config.get("enabled", True):
            raise ValueError("Reference monitoring requires a master sensor stream")
