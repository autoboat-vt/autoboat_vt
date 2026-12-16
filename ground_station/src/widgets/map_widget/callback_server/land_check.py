from __future__ import annotations

import json
import threading
from pathlib import Path

import shapefile
import shapely
from shapely import wkb
from shapely.geometry import mapping, shape
from shapely.geometry.base import BaseGeometry

from utils.console_logger import get_logger

__all__ = ["LandChecker"]

logger = get_logger(__name__)

# used to fix weird box at (0, 0) not present in the Natural Earth ocean layer
_LAND_EXCLUSIONS_POLYGON = shapely.box(xmin=-0.005, ymin=-0.005, xmax=0.005, ymax=0.005)


class LandChecker:
    """
    Point-in-ocean lookup backed by the Natural Earth 10m ocean shapefile.

    The ocean polygons are loaded once from ``app_data/git_keep/assets/ocean_layer``,
    repaired with :meth:`shapely.make_valid`, and cached as WKB so subsequent
    launches skip the expensive repair step. The prepared geometry is then used
    for vectorized ``contains_xy`` queries, where "not contained in the ocean"
    means the point is on land.

    Parameters
    ----------
    shapefile_path
        Path to the `.shp` file (without extension is also accepted by pyshp).
    cache_path
        Path to the WKB cache file, e.g. ``app_data/git_ignore/ocean_geometry.wkb``.
        Pass `None` to disable caching (rebuild the geometry on every init).

    Attributes
    ----------
    ready
        `True` once the ocean geometry has been loaded and prepared. All checks
        fail open (return `False`, i.e. "not on land") while this is `False`.
    """

    def __init__(
        self,
        shapefile_path: Path,
        cache_path: Path | None = None,
    ) -> None:
        self._lock = threading.Lock()
        self._ocean: BaseGeometry | None = None
        self._geojson: dict = {"type": "FeatureCollection", "features": []}
        self._geojson_bytes: bytes = b'{"type":"FeatureCollection","features":[]}'
        self.ready = False
        self._load_error: str | None = None

        self._shapefile_path = shapefile_path
        self._cache_path = cache_path

        self._loader = threading.Thread(target=self._load, name="LandCheckerLoader", daemon=True)
        self._loader.start()

    def _load(self) -> None:
        """Load, repair, and prepare the ocean geometry in a background thread."""

        try:
            geometry = self._load_from_cache()

            if geometry is None:
                geometry = self._build_from_shapefile()
                geometry = shapely.union(geometry, _LAND_EXCLUSIONS_POLYGON)
                self._write_cache(geometry)

            shapely.prepare(geometry)

            geojson = {
                "type": "FeatureCollection",
                "features": [{"type": "Feature", "geometry": mapping(geometry), "properties": {}}],
            }
            geojson_bytes = json.dumps(geojson, separators=(",", ":")).encode("utf-8")

            with self._lock:
                self._ocean = geometry
                self._geojson = geojson
                self._geojson_bytes = geojson_bytes
                self.ready = True

            logger.info("Ocean geometry loaded; waypoints on land will be rejected.")

        except Exception as exc:
            self._load_error = str(exc)
            logger.error(f"Failed to load ocean geometry, land checks disabled: {exc}")

    def _load_from_cache(self) -> BaseGeometry | None:
        """
        Load the repaired ocean geometry from the WKB cache, if present.

        Returns
        -------
        `BaseGeometry | None`
            The cached geometry, or None if there is no usable cache.
        """

        if self._cache_path is None or not self._cache_path.is_file():
            return None

        try:
            cached = wkb.loads(self._cache_path.read_bytes())

        except Exception as exc:
            logger.warning(f"Ignoring corrupt ocean geometry cache: {exc}")
            return None

        logger.info(f"Loaded ocean geometry from cache at {self._cache_path}.")
        return cached

    def _write_cache(self, geometry: BaseGeometry) -> None:
        """Write the repaired geometry to the WKB cache, if configured."""

        if self._cache_path is None:
            return

        try:
            self._cache_path.parent.mkdir(parents=True, exist_ok=True)
            self._cache_path.write_bytes(geometry.wkb)

        except OSError as exc:
            logger.warning(f"Could not write ocean geometry cache: {exc}")

    def _build_from_shapefile(self) -> BaseGeometry:
        """
        Build a valid ocean geometry from the Natural Earth shapefile.

        Returns
        -------
        :class:`BaseGeometry`
            The repaired ocean geometry, ready for vectorized ``contains_xy`` queries.

        Raises
        ------
        :class:`FileNotFoundError`
            If the shapefile is missing.
        :class:`RuntimeError`
            If the shapefile contains no polygon shapes.
        """

        if not self._shapefile_path.is_file():
            raise FileNotFoundError(f"Ocean shapefile not found at {self._shapefile_path}.")

        logger.info(f"Loading ocean geometry from {self._shapefile_path} (first run only)...")

        reader = shapefile.Reader(self._shapefile_path.as_posix())

        polygons: list[BaseGeometry] = []
        for shp in reader.shapes():
            if shp.shapeType == shapefile.NULL:
                continue

            polygons.append(shape(shp.__geo_interface__))

        if not polygons:
            raise RuntimeError(f"No ocean polygons found in {self._shapefile_path}.")

        merged = shapely.union_all(polygons) if len(polygons) > 1 else polygons[0]
        return shapely.make_valid(merged)

    def geojson(self) -> dict:
        """
        Get the ocean geometry as a GeoJSON FeatureCollection for the boundary overlay.

        Returns
        -------
        `dict`
            A GeoJSON FeatureCollection containing the ocean polygon(s). Check
            :attr:`ready` before serving; this may be empty until loading completes.
        """

        with self._lock:
            return self._geojson

    def geojson_bytes(self) -> bytes:
        """
        Get the ocean boundary GeoJSON FeatureCollection serialized as UTF-8 bytes.

        The serialization is done once at load time so repeated HTTP requests do
        not re-serialize the document.

        Returns
        -------
        `bytes`
            The UTF-8 encoded JSON document. Check :attr:`ready` before serving.
        """

        with self._lock:
            return self._geojson_bytes

    def is_on_land(self, lat: float, lon: float) -> bool:
        """
        Check whether a coordinate is on land.

        If the ocean geometry is missing or still loading, this fails open and
        returns False so that waypoint placement is never blocked by a data
        problem.

        Parameters
        ----------
        lat
            Latitude in decimal degrees.
        lon
            Longitude in decimal degrees.

        Returns
        -------
        `bool`
            `True` if the point is on land (or the check is unavailable).
        """

        with self._lock:
            ocean = self._ocean

        if ocean is None:
            return False

        return not shapely.contains_xy(ocean, lon, lat)
