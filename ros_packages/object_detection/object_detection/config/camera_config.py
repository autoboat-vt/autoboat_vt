"""
Information and config values for the camera connected to the boat.

Call get_camera_config() to get the correct camera config. Do not create a new instance.
Only import CameraConfig or CameraIntrinsics for type checking.

To change the resolution, change the SIZE field defined at the top of this file.

Currently we use the Zed 2i stereo camera.

Datasheet can be found at https://cdn.sanity.io/files/s18ewfw4/staging/f6eb2a45caad4faa16149f747b765864a337ae91.pdf/ZED-2i-Datasheet.pdf
We have the 2.1 mm focal length and polarizing filter, sku ZED-221120
"""

from dataclasses import dataclass, fields

import numpy as np

# SIZE = 1080
SIZE = 720

@dataclass(frozen=True, slots=True, kw_only=True)
class CameraIntrinsics:
    fx: float # Focal length in pixels (post rectification)
    cx: float # The x-coordinate of the center of the camera (post rectification)
    cy: float # The y-coordinate of the center of the camera (post rectification)

    # The following are from the camera intrinsics
    K_L: np.ndarray # Intrinsic matrix of the left camera (pre rectification)
    D_L: np.ndarray # Distortion coefficients of the left camera (pre rectification)
    K_R: np.ndarray # Intrinsic matrix of the right camera (pre rectification)
    D_R: np.ndarray # Distortion coefficients of the right camera (pre rectification)

    # The following would be calculated with cv2.stereoRectification()
    R_L: np.ndarray # 3x3 rotation matrix for the left camera (post rectification)
    P_L: np.ndarray # 3x4 projection matrix for the left camera (post rectification)
    R_R: np.ndarray # 3x3 rotation matrix for the right camera (post rectification)
    P_R: np.ndarray # 3x4 projection matrix for the right camera (post rectification)

    def __post_init__(self) -> None:
        """Sets all np.ndarray fields to non-writeable and checks for null fields."""
        for field in fields(self):
            val = getattr(self, field.name)
            if (val is None):
                raise ValueError(f"{field.name} in CameraIntrinsics should not be None")
            if isinstance(val, np.ndarray):
                val.flags.writeable = False


@dataclass(frozen=True, slots=True, kw_only=True)
class CameraConfig:
    v4l2_format: str = "YUYV" # The v4l2 format can be found using the command:
                              # v4l2-ctl --list-formats-ext -d /dev/videoX, where X is the camera device number.
    gst_format: str = "YUY2"
    name: str = "ZED 2i" # The name is used to regex search the available camera devices.
    width: int # Width of the frame (side-by-side output, so this is twice the single frame width)
    height: int # Height of the frame
    framerate_n: int = 30
    framerate_d: int = 1
    baseline: float = 0.120 # The horizontal distance between camera in meters
    gps_dist: float = 0.5 # Distance in meters forward from the gps sensor.
    altitude: float = 0.5 # distance above the waterline
    intrinsics: CameraIntrinsics

    def __post_init__(self) -> None:
        """Small input verification. Checks for null fields."""
        for field in fields(self):
            val = getattr(self, field.name)
            if (val is None):
                raise ValueError(f"{field.name} in CameraConfig should not be None")

    @property
    def frame_width(self) -> int:
        """Convert side-by-side width to individual frame width."""
        return self.width // 2


ZED_2i_INTRINSICS_1080 = CameraIntrinsics(
    fx=1061.0330810546875,
    cx=991.9850463867188,
    cy=533.777587890625,
    K_L=np.array([[1061.0330810546875, 0.0, 991.9850463867188],
                  [0.0, 1061.8021240234375, 533.777587890625],
                  [0.0, 0.0, 1.0]], dtype=np.float64),
    D_L=np.array([0.07877614349126816, 0.20320066809654236, -0.00012128995876992121, 0.00017200238653458655,
                  0.21526065468788147, 0.17540740966796875, 0.10036060959100723, 0.28733503818511963,
                  0.0, 0.0, 0.0, 0.0], dtype=np.float64),
    K_R=np.array([[1068.605224609375, 0.0, 960.368408203125],
                  [0.0, 1069.7427978515625, 536.7178344726562],
                  [0.0, 0.0, 1.0]], dtype=np.float64),
    D_R=np.array([0.14564882218837738, 0.3270948529243469, -0.0003051207750104368, 2.642720573931001e-05,
                  0.3803323209285736, 0.2587413191795349, 0.1948343962430954, 0.4878143072128296,
                  0.0, 0.0, 0.0, 0.0], dtype=np.float64),
    R_L=np.array([[0.9999925136088993, -0.0011507704266139594, 0.003694381352908349],
                  [0.0011459168060606033, 0.9999984779918559, 0.0013156324126966542],
                  [-0.003695889720902682, -0.0013113891096775943, 0.9999923102993212]], dtype=np.float64),
    P_L=np.array([[1055.136826414158, 0.0, 967.6774291992188, 0.0],
                  [0.0, 1055.136826414158, 534.442985534668, 0.0],
                  [0.0, 0.0, 1.0, 0.0]], dtype=np.float64),
    R_R=np.array([[0.9999658359842668, -0.0033255954407495924, 0.007567514734114824],
                  [0.0033355326873875436, 0.9999935909155101, -0.001300903376447338],
                  [-0.007563139954935958, 0.0013261006251218234, 0.9999705197510346]], dtype=np.float64),
    P_R=np.array([[1055.136826414158, 0.0, 967.6774291992188, -126.56124687829684],
                  [0.0, 1055.136826414158, 534.442985534668, 0.0],
                  [0.0, 0.0, 1.0, 0.0]], dtype=np.float64)
)

ZED_2i_INTRINSICS_720 = CameraIntrinsics(
    fx=523.6921789473652,
    cx=641.3150329589844,
    cy=354.9832954406738,
    K_L=np.array([[530.5165405273438, 0.0, 654.4925537109375],
                  [0.0, 530.9010620117188, 355.3887939453125],
                  [0.0, 0.0, 1.0]], dtype=np.float64),
    D_L=np.array([0.07877614349126816, 0.20320066809654236, -0.00012128995876992121, 0.00017200238653458655,
                  0.21526065468788147, 0.17540740966796875, 0.10036060959100723, 0.28733503818511963,
                  0.0, 0.0, 0.0, 0.0], dtype=np.float64),
    K_R=np.array([[534.3026123046875, 0.0, 638.6842041015625],
                  [0.0, 534.8713989257812, 356.8589172363281],
                  [0.0, 0.0, 1.0]], dtype=np.float64),
    D_R=np.array([0.14564882218837738, 0.3270948529243469, -0.0003051207750104368, 2.642720573931001e-5, 0.3803323209285736,
                  0.2587413191795349, 0.1948343962430954, 0.4878143072128296,
                  0.0, 0.0, 0.0, 0.0], dtype=np.float64),
    R_L=np.array([[0.9999925136098534, -0.0011507704653037011, 0.0036943810825668666],
                  [0.0011444966452123354, 0.9999979002804893, 0.0016998711838965956],
                  [-0.00369632948695607, -0.001695630251242573, 0.9999917309589988]], dtype=np.float64),
    P_L=np.array([[523.6921789473652, 0.0, 641.3150329589844, 0.0],
                  [0.0, 523.6921789473652, 354.9832954406738, 0.0],
                  [0.0, 0.0, 1.0, 0.0]], dtype=np.float64),
    R_R=np.array([[0.9999670985488358, -0.002919120190827444, 0.0075683919781248075],
                  [0.0029319653564169983, 0.9999942793410731, -0.0016866725458230143],
                  [-0.007563425082051841, 0.0017088073149322711, 0.9999699368373973]], dtype=np.float64),
    P_R=np.array([[523.6921789473652, 0.0, 641.3150329589844, -62.81568015819989],
                  [0.0, 523.6921789473652, 354.9832954406738, 0.0],
                  [0.0, 0.0, 1.0, 0.0]], dtype=np.float64)
)

ZED_2i_CONFIG_1080 = CameraConfig(
    width=3840,
    height=1080,
    intrinsics=ZED_2i_INTRINSICS_1080
)

ZED_2i_CONFIG_720 = CameraConfig(
    width=2560,
    height=720,
    intrinsics=ZED_2i_INTRINSICS_720
)

def get_camera_config() -> CameraConfig:
    """Return the camera configuration based on the size class selected at the top of this file."""
    match (SIZE):
        case 1080:
            return ZED_2i_CONFIG_1080
        case 720:
            return ZED_2i_CONFIG_720
        case _:
            raise ValueError("Expected a valid size for camera config")
