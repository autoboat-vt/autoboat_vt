from typing import Optional

import navpy
import numpy as np
import numpy.typing as npt

# used to specify what is available to import from this file
__all__ = ["Position"]



class Position:
    """
    A position that describes a point on the earth which is stored internally as its longitude and latitude.

    Whenever a function such as :func:`get_local_coordinates` is called, this class converts to the proper
    local coordinate system (NED) using ``navpy``.


    The constructor supports two mutually exclusive initialization schemes:
    1. Global: Provide `longitude` and `latitude` only.

    >>> Position(longitude=longitude, latitude=latitude)

    2. Local: Provide `local_x`, `local_y`, and a reference global point
    (`reference_longitude`, `reference_latitude`) to calculate the position.

    >>> Position(local_x=local_x, local_y=local_y, reference_longitude=reference_longitude, reference_latitude=reference_latitude)

    Parameters
    ----------
    longitude
        The global longitude in degrees.
    latitude
        The global latitude in degrees.
    local_x
        The local x-coordinate (east) relative to the reference point.
    local_y
        The local y-coordinate (north) relative to the reference point.
    reference_longitude
        The longitude of the origin for local coordinates.
    reference_latitude
        The latitude of the origin for local coordinates.

    Raises
    ------
    :class:`Exception`
        If the provided parameters do not match one of the two supported initialization schemes.
    """

    def __init__(
        self, longitude: Optional[float] = None, latitude: Optional[float] = None,
        local_x: Optional[float] = None, local_y: Optional[float] = None,
        reference_longitude: Optional[float] = None, reference_latitude: Optional[float] = None
    ) -> None:

        is_using_longitude_latitude_coordinates = (
            longitude is not None and latitude is not None and
            local_x is None and local_y is None and reference_longitude is None and reference_latitude is None
        )

        is_using_local_coordinates = (
            longitude is None and latitude is None and
            local_x is not None and local_y is not None and reference_longitude is not None and reference_latitude is not None
        )

        if not (is_using_local_coordinates or is_using_longitude_latitude_coordinates):
            raise Exception(
                "Incorrect parameters passed to construct the Position object. "
                "The Position Object only supports the following initialization scheme:"
                "Position(longitude=longitude, latitude=latitude) or "
                "Position(local_x=local_x, local_y=local_y, reference_longitude=reference_longitude, "
                "reference_latitude=reference_latitude)"
            )

        if is_using_longitude_latitude_coordinates:
            self.longitude = longitude
            self.latitude = latitude

        else:
            self.set_local_coordinates(local_x, local_y, reference_longitude, reference_latitude)

    def __eq__(self, other: object) -> bool:
        """Compare two positions by their latitude and longitude values."""
        if not isinstance(other, Position):
            return NotImplemented
        return self.latitude == other.latitude and self.longitude == other.longitude

    def __hash__(self) -> int:
        """Hash a position by its latitude and longitude values."""
        return hash((self.latitude, self.longitude))




    def set_longitude_latitude(self, longitude: float, latitude: float) -> None:
        """
        Sets the position using longitude and latitude.

        Parameters
        ----------
        longitude
            The longitude to set the position to.
        latitude
            The latitude to set the position to.
        """

        self.longitude = longitude
        self.latitude = latitude

    def get_longitude_latitude(self) -> npt.NDArray[np.float64]:
        """
        Gets the longitude and latitude of this position.

        Returns
        -------
        :class:`numpy.ndarray[float64]`
            An array where the first element is the longitude and the second element is the latitude.
        """

        return np.array([self.longitude, self.latitude], dtype=np.float64)

    def get_latitude_longitude(self) -> npt.NDArray[np.float64]:
        """
        Gets the latitude and longitude of this position.

        Returns
        -------
        :class:`numpy.ndarray[float64]`
            An array where the first element is the latitude and the second element is the longitude.
        """

        return np.array([self.latitude, self.longitude], dtype=np.float64)



    def set_local_coordinates(
        self, local_x: float, local_y: float, reference_longitude: float, reference_latitude: float
    ) -> None:
        """
        Sets the position using local NED coordinates.

        Parameters
        ----------
        local_x
            The local x coordinate (east).
        local_y
            The local y coordinate (north).
        reference_longitude
            The reference longitude for the NED frame.
        reference_latitude
            The reference latitude for the NED frame.
        """

        if local_x == 0.0 and local_y == 0.0:
            self.latitude = float(reference_latitude)
            self.longitude = float(reference_longitude)
            return

        latitude, longitude, _ = navpy.ned2lla([local_y, local_x, 0], reference_latitude, reference_longitude, 0)
        if not np.isfinite(latitude) or not np.isfinite(longitude):
            # navpy.ecef2lla computes z * (... / z), which yields NaN on the equator (z == 0).
            ref_ecef = navpy.lla2ecef(reference_latitude, reference_longitude, 0)
            delta_ecef = navpy.ned2ecef([local_y, local_x, 0], reference_latitude, reference_longitude, 0)
            x, y, z = np.asarray(ref_ecef) + np.asarray(delta_ecef)
            if abs(z) < 1e-9:
                latitude = 0.0
                longitude = float(np.degrees(np.arctan2(y, x)))

        self.latitude = float(latitude)
        self.longitude = float(longitude)

    def get_local_coordinates(self, reference_longitude_latitude: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        """
        Gets the local NED coordinates of this position with respect to a reference position.

        Parameters
        ----------
        reference_longitude_latitude
            Array where the first element is the reference longitude and the second element is the reference latitude.

        Returns
        -------
        :class:`numpy.ndarray[float64]`
            Array where the first element is the local x coordinate (east)
            and the second element is the local y coordinate (north).
        """

        reference_latitude: float = reference_longitude_latitude[1]
        reference_longitude: float = reference_longitude_latitude[0]

        local_y, local_x, _ = navpy.lla2ned(self.latitude, self.longitude, 0, reference_latitude, reference_longitude, 0)

        return np.array([local_x, local_y], dtype=np.float64)
