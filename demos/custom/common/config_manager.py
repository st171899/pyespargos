"""Re-export the shared configuration manager for custom demos."""

from demos.common.config_manager import ConfigManager, deep_update

__all__ = ["ConfigManager", "deep_update"]
