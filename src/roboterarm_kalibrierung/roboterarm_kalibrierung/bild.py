"""Synthetic camera images of the ChArUco board and corner detection. Needs OpenCV with aruco.

Works with the older aruco interface (OpenCV 4.5 and 4.6, Ubuntu 22.04 and 24.04)
and with the newer one (OpenCV 4.7 and later).

The board image ("texture") is drawn by OpenCV itself. Which texture pixel
belongs to which point of the board frame is measured by detecting the
corners in the flat texture, so drawing and detection always agree.
"""
import cv2
import numpy as np

from . import geo

NEW_API = hasattr(cv2.aruco, 'CharucoDetector')
TEXTURE_PX_PER_M = 6000.0


class BoardImages:
    def __init__(self, board):
        self.board = board
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, board.dictionary))
        size = (board.squares_x, board.squares_y)
        if NEW_API:
            self.cv_board = cv2.aruco.CharucoBoard(size, board.square, board.marker, self.dictionary)
            self.detector = cv2.aruco.CharucoDetector(self.cv_board)
        else:
            self.cv_board = cv2.aruco.CharucoBoard_create(size[0], size[1], board.square, board.marker, self.dictionary)
            self.params = cv2.aruco.DetectorParameters_create()
            self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
        w, h = board.size
        self.texture_size = (int(round(w * TEXTURE_PX_PER_M)), int(round(h * TEXTURE_PX_PER_M)))
        if NEW_API:
            tex = self.cv_board.generateImage(self.texture_size, marginSize=0, borderBits=1)
        else:
            tex = self.cv_board.draw(self.texture_size, marginSize=0, borderBits=1)
        pad = 60      # white rim around the printed area, like the real board
        self.texture = cv2.copyMakeBorder(tex, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        self.texture_to_board = self._fit_texture()

    def detect(self, gray):
        """Corner numbers and sub-pixel positions found in a grey image."""
        if NEW_API:
            corners, ids, _, _ = self.detector.detectBoard(gray)
        else:
            marker_corners, marker_ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
            if marker_ids is None or len(marker_ids) == 0:
                return np.zeros(0, int), np.zeros((0, 2))
            _, corners, ids = cv2.aruco.interpolateCornersCharuco(marker_corners, marker_ids, gray, self.cv_board)
            if ids is None or len(ids) == 0:
                return np.zeros(0, int), np.zeros((0, 2))
            # the older interface leaves its corners about half a pixel off; refine them the usual way
            corners = cv2.cornerSubPix(gray, corners.astype(np.float32), (5, 5), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001))
        if ids is None or len(ids) == 0:
            return np.zeros(0, int), np.zeros((0, 2))
        return ids.ravel().astype(int), corners.reshape(-1, 2).astype(float)

    def _fit_texture(self):
        """Affine map from texture pixels to the board frame, from the corners found in the texture."""
        ids, uv = self.detect(self.texture)
        if len(ids) < len(self.board.corners()) * 0.9:
            raise RuntimeError('Brettbild nicht lesbar')
        target = self.board.corners()[ids][:, :2]
        a = np.column_stack([uv, np.ones(len(uv))])
        m, *_ = np.linalg.lstsq(a, target, rcond=None)
        error = np.abs(a @ m - target).max()
        if error > 0.3 / TEXTURE_PX_PER_M:
            raise RuntimeError(f'Ecken des Brettbilds passen nicht zum Brettrahmen ({error * 1000:.2f} mm)')
        return np.vstack([m.T, [0, 0, 1]])

    def render(self, camera, camera_pose, board_pose, rng=None, blur=0.7, noise=2.0, light=(60, 230), supersample=2):
        """Grey image the camera at camera_pose sees of the board at board_pose."""
        rng = rng or np.random.default_rng()
        rel = geo.inverse(camera_pose) @ board_pose
        h_plane = camera.matrix @ np.column_stack([rel[:3, 0], rel[:3, 1], rel[:3, 3]])
        # pixel centres: output pixel j covers supersampled pixels k*j .. k*j+k-1, its centre lies at k*j + (k-1)/2
        shift = (supersample - 1) / 2.0
        s = np.array([[supersample, 0, shift], [0, supersample, shift], [0, 0, 1.0]])
        h = s @ h_plane @ self.texture_to_board
        size = (camera.width * supersample, camera.height * supersample)
        dark, bright = light
        tex = (dark + (bright - dark) * (self.texture.astype(np.float32) / 255.0))
        img = cv2.warpPerspective(tex, h, size, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                                  borderValue=110.0)
        img = cv2.resize(img, (camera.width, camera.height), interpolation=cv2.INTER_AREA)
        if blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), blur)
        img = img + rng.normal(0, noise, img.shape)
        return np.clip(np.round(img), 0, 255).astype(np.uint8)
