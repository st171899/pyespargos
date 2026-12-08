"""Declared wiring and reference-source discovery for one clock network."""

from dataclasses import dataclass

from .board import Board


def _address(board):
    host = board.host if isinstance(board, Board) else board
    if not isinstance(host, str) or not host.strip():
        raise ValueError("A clock group needs board addresses or Board objects")
    return host


@dataclass(frozen=True)
class ClockGroup:
    """Measurement boards sharing one clock, with an optional expected master.

    A reference-only controller is outside the measurement group.
    The ordering of boards is preserved.
    """

    boards: tuple[str | Board, ...]
    master: str | Board | None = None
    reference_controller: str | Board | None = None

    def __init__(self, boards, *, master=None, reference_controller=None):
        items = (boards,) if isinstance(boards, (str, Board)) else tuple(boards)
        hosts = [_address(b) for b in items]
        if not hosts or len(hosts) != len(set(hosts)):
            raise ValueError("A clock group needs distinct measurement boards")
        if master is not None and _address(master) not in hosts:
            raise ValueError("The clock master must be a board in the group")
        if reference_controller is not None and (master is not None or _address(reference_controller) in hosts):
            raise ValueError("Specify a separate reference controller or an in-group master")
        object.__setattr__(self, "boards", items)
        object.__setattr__(self, "master", master)
        object.__setattr__(self, "reference_controller", reference_controller)

    @property
    def hosts(self):
        return tuple(_address(b) for b in self.boards)

    @property
    def master_host(self):
        master = self.reference_controller if self.reference_controller is not None else self.master
        return None if master is None else _address(master)

    def _resolve_master(self, sources):
        hosts = self.hosts
        if self.reference_controller is not None:
            if sources.get(self.master_host) == 1 and all(sources[h] == 2 for h in hosts):
                return self.master_host
            hosts = (*hosts, self.master_host)
            masters = []
        else:
            masters = [h for h in hosts if sources[h] == 1 or (len(hosts) == 1 and sources[h] == 0)]
        if len(masters) == 1:
            master = masters[0]
            if self.master_host in (None, master) and all(sources[h] == 2 for h in hosts if h != master):
                return master
        names = {0: "Internal", 1: "Master", 2: "Slave"}
        roles = ", ".join(f"{h}={names.get(sources[h], 'unknown')}" for h in hosts)
        expected = f" (expected master {self.master_host})" if self.master_host else ""
        raise ValueError(f"Clock group requires exactly one clock source{expected}: {roles}")
