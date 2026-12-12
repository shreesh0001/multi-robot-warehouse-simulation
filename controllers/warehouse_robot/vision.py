"""
vision.py
---------
Camera-based shelf identification.

This is the ONLY module allowed to touch the Camera device or raw
pixels - everything else in the controller works with the shelf letter
this module returns, never with an image. That boundary is deliberate:
it is what lets us honestly say "the robot identifies the shelf using
its own camera", not "the robot is told the answer".

Detection method: each shelf has a uniquely colored marker plate
(warehouse.wbt). We scan the camera frame, keep only strongly saturated
pixels (this rejects the brown shelf wood, tan floor, gray walls and
white robot body, which are all low-saturation), classify each kept
pixel by nearest known marker color, and if one color dominates enough
of the frame we call that a confident detection. This "colored marker"
approach is the simplified alternative to full QR/AprilTag decoding
that is explicitly acceptable for this project - the pipeline
(camera -> per-pixel classification -> shelf ID) is the same shape a
real QR decoder would slot into later.
"""

from warehouse_map import MARKER_COLORS

MIN_CHANNEL_SPAN = 60             # max(r,g,b)-min(r,g,b), 0-255: saturation gate
MIN_BRIGHTNESS = 60                # rejects near-black / shadowed pixels
MAX_COLOR_DIST_SQ = 0.16           # rejects pixels that don't match any marker well
DETECTION_PIXEL_FRACTION = 0.008   # min. fraction of sampled pixels required
SAMPLE_STEP = 2                    # subsample the image for speed


def _display_ref(rgb):
    """Reference colour as the CAMERA reports it: the renderer's gamma curve lifts
    mid-level channels (an orange (1, 0.5, 0) comes back as roughly (1, 0.78, 0)),
    which otherwise makes orange look like yellow. Normalised to peak = 1."""
    g = [c ** (1.0 / 2.2) for c in rgb]
    peak = max(g) or 1.0
    return tuple(c / peak for c in g)


_DISPLAY_REFS = {letter: _display_ref(rgb) for letter, rgb in MARKER_COLORS.items()}


def _nearest_marker_color(r, g, b):
    # Compare CHROMA, not brightness: a marker in shade or partly lit (e.g. yellow
    # rendering as dull olive) must still match. Scale so the brightest channel = 1.
    peak = float(max(r, g, b, 1))
    rn, gn, bn = r / peak, g / peak, b / peak
    best_letter, best_dist = None, None
    for letter, (mr, mg, mb) in _DISPLAY_REFS.items():
        d = (rn - mr) ** 2 + (gn - mg) ** 2 + (bn - mb) ** 2
        if best_dist is None or d < best_dist:
            best_letter, best_dist = letter, d
    return best_letter, best_dist


def scan_votes(camera):
    """Low-level scan: returns (votes, samples, avg_brightness) without
    making a pass/fail decision. Exposed separately so callers (e.g.
    task_manager's diagnostic printout) can see what the camera is
    actually looking at even when nothing clears the detection bar."""
    image = camera.getImage()
    width = camera.getWidth()
    height = camera.getHeight()

    votes = {letter: 0 for letter in MARKER_COLORS}
    samples = 0
    brightness_sum = 0.0

    if image is None:
        return votes, 0, 0.0

    for y in range(0, height, SAMPLE_STEP):
        for x in range(0, width, SAMPLE_STEP):
            r = camera.imageGetRed(image, width, x, y)
            g = camera.imageGetGreen(image, width, x, y)
            b = camera.imageGetBlue(image, width, x, y)
            samples += 1
            brightness = (r + g + b) / 3.0
            brightness_sum += brightness

            span = max(r, g, b) - min(r, g, b)
            if brightness < MIN_BRIGHTNESS or span < MIN_CHANNEL_SPAN:
                continue

            letter, dist_sq = _nearest_marker_color(r, g, b)
            if dist_sq < MAX_COLOR_DIST_SQ:
                votes[letter] += 1

    avg_brightness = brightness_sum / samples if samples else 0.0
    return votes, samples, avg_brightness


def detect_shelf_marker(camera):
    """Scan the current camera frame for a marker plate.

    Returns the detected shelf letter (e.g. "A"), or None if no marker
    fills enough of the frame to count as a confident detection.
    """
    votes, samples, _ = scan_votes(camera)
    if samples == 0:
        return None

    best_letter = max(votes, key=votes.get)
    if votes[best_letter] / samples >= DETECTION_PIXEL_FRACTION:
        return best_letter
    return None


# ---------------------------------------------------------------------------
# Packing-station marker - a second, independent landmark.
#
# This is a bright, low-saturation (white-ish) plate rather than one of the
# 8 hue-coded shelf markers, and is detected with its own simple
# brightness/saturation test instead of _nearest_marker_color - so it can
# never be confused with a shelf letter, and the shelf classifier's
# thresholds don't need to accommodate a 9th color.
#
# Why this exists: dead-reckoning drift is only corrected when a shelf
# marker is confirmed. On a real order (shelf -> packing -> next shelf)
# that means drift builds up over the WHOLE round trip before it can be
# corrected again. Confirming this marker at the packing station lets us
# correct pose there too, roughly halving how much uncorrected drift the
# robot carries into its next shelf approach.
# ---------------------------------------------------------------------------

PACK_MIN_BRIGHTNESS = 190   # bright/white plate under the scene's default lighting
PACK_MAX_SPAN = 40          # low color span = white/gray, not one of the hued markers
PACK_DETECTION_FRACTION = 0.02


def scan_pack_votes(camera):
    """Same shape as scan_votes(), but for the white packing marker."""
    image = camera.getImage()
    width = camera.getWidth()
    height = camera.getHeight()
    if image is None:
        return 0, 0, 0.0

    hits = 0
    samples = 0
    brightness_sum = 0.0

    for y in range(0, height, SAMPLE_STEP):
        for x in range(0, width, SAMPLE_STEP):
            r = camera.imageGetRed(image, width, x, y)
            g = camera.imageGetGreen(image, width, x, y)
            b = camera.imageGetBlue(image, width, x, y)
            samples += 1
            brightness = (r + g + b) / 3.0
            brightness_sum += brightness
            span = max(r, g, b) - min(r, g, b)
            if brightness >= PACK_MIN_BRIGHTNESS and span <= PACK_MAX_SPAN:
                hits += 1

    avg_brightness = brightness_sum / samples if samples else 0.0
    return hits, samples, avg_brightness


def detect_packing_marker(camera):
    """Returns True if the white packing-station marker fills enough of
    the frame to count as a confident detection."""
    hits, samples, _ = scan_pack_votes(camera)
    if samples == 0:
        return False
    return hits / samples >= PACK_DETECTION_FRACTION


# ---------------------------------------------------------------------------
# Dock beacon - the camera's guide into the cave.
#
# A bright white 0.30 m wide panel on the back wall of every cave. It is
# visible through the cave mouth the whole way in. We return its horizontal
# position and apparent width in the image; task_manager turns those into
# bearing + range (pinhole model, known width) and steers onto the cave's
# centre line. Scans a band of rows at full horizontal resolution and takes
# the median of the longest white run per row, so single stray pixels do not
# matter.
# ---------------------------------------------------------------------------
BEACON_MIN_BRIGHTNESS = 205
BEACON_MAX_SPAN = 45
BEACON_ROWS = range(18, 110, 6)
BEACON_MIN_ROWS = 2


def locate_beacon(camera):
    """Returns {"cx": 0..1 image x of beacon centre, "frac": beacon width / image
    width, "rows": n} or None when the beacon is not visible."""
    image = camera.getImage()
    if image is None:
        return None
    width = camera.getWidth()
    runs = []
    for y in BEACON_ROWS:
        best, start = None, None
        for x in range(width + 1):
            white = False
            if x < width:
                r = camera.imageGetRed(image, width, x, y)
                g = camera.imageGetGreen(image, width, x, y)
                b = camera.imageGetBlue(image, width, x, y)
                white = ((r + g + b) / 3.0 >= BEACON_MIN_BRIGHTNESS
                         and max(r, g, b) - min(r, g, b) <= BEACON_MAX_SPAN)
            if white and start is None:
                start = x
            elif not white and start is not None:
                if best is None or (x - start) > (best[1] - best[0] + 1):
                    best = (start, x - 1)
                start = None
        if best and best[1] - best[0] >= 1:
            runs.append(best)
    if len(runs) < BEACON_MIN_ROWS:
        return None
    widths = sorted(b - a + 1 for a, b in runs)
    centres = sorted((a + b) / 2.0 for a, b in runs)
    return {"cx": (centres[len(centres) // 2] + 0.5) / width,
            "frac": widths[len(widths) // 2] / float(width),
            "rows": len(runs)}


# ---------------------------------------------------------------------------
# Facade landmarks - the machine's two colour-coded pilasters.
#
# Only the LOWER half of the image is scanned (below the camera's horizon):
# the pilasters sit there, while the coloured dummy products behind the glass
# are higher up and must not be mistaken for them. Returns the horizontal
# extent of every blob of the machine's colour, in image columns.
# ---------------------------------------------------------------------------
FACADE_ROWS = range(74, 128, 2)
FACADE_MIN_COL_HITS = 3
FACADE_MIN_BLOB_COLS = 2


def find_color_blobs(camera, letter):
    """List of (x_first_col, x_last_col) for blobs of `letter`'s colour."""
    image = camera.getImage()
    if image is None:
        return []
    width = camera.getWidth()
    on = []
    for x in range(width):
        hits = 0
        for y in FACADE_ROWS:
            r = camera.imageGetRed(image, width, x, y)
            g = camera.imageGetGreen(image, width, x, y)
            b = camera.imageGetBlue(image, width, x, y)
            if (r + g + b) / 3.0 < MIN_BRIGHTNESS or max(r, g, b) - min(r, g, b) < MIN_CHANNEL_SPAN:
                continue
            lt, d = _nearest_marker_color(r, g, b)
            if lt == letter and d < MAX_COLOR_DIST_SQ:
                hits += 1
        on.append(hits >= FACADE_MIN_COL_HITS)
    blobs, start, gap = [], None, 0
    for x in range(width + 1):
        v = on[x] if x < width else False
        if v:
            if start is None:
                start = x
            last, gap = x, 0
        elif start is not None:
            gap += 1
            if gap > 2 or x == width:
                if last - start + 1 >= FACADE_MIN_BLOB_COLS:
                    blobs.append((start, last))
                start = None
    return blobs
