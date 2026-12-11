"""Keep custom demo trigger settings stable across controller firmware."""

from espargos import EspargosHTTPStatusError
from espargos.iq import control as iq_control


def demo_iq_config(config):
    trigger = config.get("trigger", {})
    if trigger.get("mode") != "batched_accumulate":
        return config
    interval = trigger["profile_period_chunks"]
    return {
        **config,
        "trigger": dict(
            mode="radar",
            vector_chunks=trigger["profile_length_chunks"],
            interval_chunks=interval,
            pulses=trigger["profiles_per_batch"],
            cycle_windows=trigger.get("batch_period_chunks", 0) // interval,
        ),
    }


def set_iq_config(board, config):
    trigger = config.get("trigger", {})
    if trigger.get("mode") != "radar" or trigger.get("offset_chunks") or "accumulation_chunks" in trigger:
        iq_control.set_config(board, config)
        return
    interval = trigger.get("interval_chunks", 24)
    translated = dict(
        mode="batched_accumulate",
        profile_length_chunks=trigger.get("vector_chunks", 1),
        profile_period_chunks=interval,
        profiles_per_batch=trigger.get("pulses", 256),
        batch_period_chunks=interval * trigger.get("cycle_windows", 0),
    )
    try:
        iq_control.set_config(board, {**config, "trigger": translated})
    except EspargosHTTPStatusError as error:
        if error.status != 400 or "unknown trigger mode" not in (error.body or "").lower():
            raise
        iq_control.set_config(board, config)
