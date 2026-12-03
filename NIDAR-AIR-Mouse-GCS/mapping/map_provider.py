"""
Abstract Base MapProvider for NIDAR AirMouse GCS.
Defines the Qt signal interface when PySide6 is installed, with a headless fallback
for Raspberry Pi 5 / ARM64 environments without desktop GUI libraries.
"""
try:
    from PySide6.QtCore import QObject, Signal
    PYSIDE6_AVAILABLE = True
except ImportError:
    PYSIDE6_AVAILABLE = False

    class Signal:  # type: ignore[no-redef]
        def __init__(self, *args, **kwargs):
            self._callbacks = []

        def connect(self, fn):
            self._callbacks.append(fn)

        def emit(self, *args, **kwargs):
            for fn in list(self._callbacks):
                fn(*args, **kwargs)

    class QObject:  # type: ignore[no-redef]
        def __init__(self, parent=None):
            pass


from communication.message_models import MapData


class BaseMapProvider(QObject):
    """
    Abstract interface for receiving 2D occupancy grid map updates.
    Emits `map_updated` signal whenever a new map slice or complete map is available.
    """
    map_updated = Signal(object)  # Emits MapData object

    def __init__(self, parent=None):
        super().__init__(parent)
        self._is_running = False

    def start(self):
        """Starts receiving or generating map data."""
        self._is_running = True

    def stop(self):
        """Stops receiving or generating map data."""
        self._is_running = False

    def is_running(self) -> bool:
        return self._is_running
