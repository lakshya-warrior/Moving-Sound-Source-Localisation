"""
Every tunable number of the system lives here.  Edit this file (or calib.json, which the
calibration command writes) - nothing else should need changing for a new room.

COORDINATE CONVENTIONS (used everywhere in this project)
  * World/room frame: metres, x to the right, y forward, angles in degrees measured
    counter-clockwise from +x (atan2(y, x)).  0 deg = +x, 90 deg = +y.
  * Node frame: each node has an origin `pos` (world metres) and a `heading_deg`.  Mic
    coordinates in `mics` are in the node frame.  node-frame vector v -> world: R(heading) @ v.
    A local bearing b therefore becomes the world bearing b + heading_deg.
  * Bearing = direction FROM the node origin TOWARDS the source.
  * Channel k of the serial stream is mics[k] (ch0=Mic1, ch1=Mic2, ch2=Mic3).
  * cal[k] = hardware delay of channel k in samples (fractions allowed): the recorded channel is
    x_k(t) = true_k(t - cal[k]/fs).  The DSP removes it with a phase advance.  cal[0] is the
    reference and should be 0.
"""
import math

# ------------------------------- audio / link --------------------------------------
# These three MUST match mic_node.ino (the firmware reports them and the host checks).
FS = 12000            # Hz.  12 kHz keeps the 300-4000 Hz analysis band and fits 921600 baud.
BAUD = 1000000         # 16 kHz needs 2000000 baud (CH340 / CP2102N) - see README "link budget".
CHUNK = 384           # samples per channel per frame.  Week 10 Wi-Fi v2: samples are sent as 8-bit
                      # mu-law, so 384 x 3 mics = 1178-byte frames still fit in ONE Wi-Fi packet
                      # (max ~1470 bytes): 31 packets/s per board instead of 94 in v1, half the
                      # bytes.  Must equal CHUNK in mic_node_wifi.ino.
WIFI_PORT = 6100      # UDP port the ESP32 listens on for "HELLO <name>" from the laptop

TEMP_C = 22.0         # air temperature; speed of sound changes 0.17 %/degC


def speed_of_sound(temp_c=None):
    t = TEMP_C if temp_c is None else temp_c
    return 331.3 + 0.606 * t


C = speed_of_sound()

# ------------------------------- DOA analysis --------------------------------------
FRAME = 1024          # samples per FFT sub-frame (85 ms at 12 kHz)
FRAME_HOP = 512       # sub-frame hop (50 % overlap)
WINDOW_S = 0.60       # analysis window: cross-spectra of the sub-frames inside it are averaged
UPDATE_S = 0.17      # a new bearing is produced this often (rounded to whole sub-frame hops)
FMIN, FMAX = 300.0, 4000.0   # analysis band (Hz)
MIN_RMS = 20.0        # sub-frames quieter than this (int16 rms after DC removal) are ignored.
                      # INMP441 self-noise is ~6 at GAIN_SHIFT 14; set ~2x your room's idle rms
                      # (node --diag prints it).  Diffuse noise above it is rejected by the
                      # coherence tests below, so it does not need to be tight.
MIN_ACTIVE = 2        # sub-frames needed in a window to produce a bearing
METHOD = "combined"   # "gcc" | "srp" | "combined"
SRP_GRID_DEG = 1.0    # SRP-PHAT search grid (parabolic refinement goes below this)
SRP_ELEVATIONS_DEG = tuple(range(0, 55, 5))   # SRP also searches these up/down tilts, so a
                      # speaker higher or lower than the mics does not shift the bearing.
                      # (0,) = old flat-only search
GCC_INTERP = 16       # GCC-PHAT up-sampling factor for sub-sample peaks
WEIGHTING = "coherence"   # "coherence": PHAT x inter-mic coherence weight per frequency bin
                          # (ML-like; ignores incoherent noise bins); "phat": plain PHAT
SIGMA_FLOOR_DEG = 2.5     # never report a bearing better than this
SIGMA_MAX_DEG = 25.0      # bearings worse than this are not sent as valid
SRP_MIN_COHERENCE = 0.12  # SRP peak (normalised, 1 = perfect) below this -> reject
SRP_MIN_PEAK_RATIO = 1.05 # main / best side lobe (>25 deg away) below this -> ambiguous
GCC_MAX_RESID = 0.6       # GCC-LS fit residual (samples) above this -> GCC inconsistent

# ------------------------------- room / geometry -----------------------------------
# Room rectangle (world metres) used for plot limits, sanity checks and the simulator walls.
ROOM = dict(xmin=-4.3, xmax=4.8, ymin=-4.0, ymax=4.5)
ROOM_MARGIN = 0.75    # fixes further than this outside ROOM are rejected

# EDIT THIS: node origin (world), heading and mic positions in the node frame (metres).
NODES = {
    "A": dict(pos=(-0.1365, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1365, 0.00), (0.1365, -0.081)], cal=[0.0, 0.0, 0.0]),
    "B": dict(pos=(-1.2, 2.2365), heading_deg=90.0,
              mics=[(0.00, 0.00), (0.1365, 0.00), (0.1365, -0.081)], cal=[0.0, 0.0, 0.0]),
    "C": dict(pos=(1.2, 1.5), heading_deg=90.0,
              mics=[(0.00, 0.00), (0.1365, 0.00), (0.1365, -0.081)], cal=[0.0, 0.0, 0.0]),
}
CALIB_FILE = "calib.json"   # written by `locate.py node --calib`; overrides NODES[*]["cal"]

# ------------------------------- networking / timing -------------------------------
FUSE_PORT = 5005
SYNC_PERIOD_S = 1.0         # node -> fuse clock-sync ping period
SYNC_MAX_RTT_S = 0.25       # sync samples slower than this are ignored
MSG_VERSION = 3             # week 9: messages carry GCC/SRP results and diagnostic curves, and are signed
MAX_DATAGRAM = 8192         # bytes; larger UDP datagrams are dropped unread
DIAG_PERIOD_S = 0.5         # a node sends its GCC/SRP curves ("diag" message) this often

# ------------------------------- security (week 9, see SECURITY.md) -------------------
KEY_FILE = "secret.key"     # shared secret for message signing; create with `locate.py keygen` and
                            # copy the SAME file to every laptop.  No file = unsigned (insecure) mode.
MAX_CLOCK_SKEW_S = 30.0     # signed messages whose wall-clock time is further off are rejected (replay)
RATE_LIMIT_PER_S = 200      # datagrams per second accepted from one IP address (flood protection)

# ------------------------------- fusion / tracking ---------------------------------
REORDER_S = 0.03            # fusion holds measurements this long before applying them
OOSM_S = 0.8                # a measurement up to this much older than the newest applied one is
                            # still used exactly (tracker rolled back and re-run in time order)
STALE_S = 1.0               # measurements older than this (vs fusion clock) are dropped
SYNC_TOL_S = 0.25           # bearings combined into one snapshot fix must be this close in time
MIN_CROSS_DEG = 12.0        # two-ray fixes need at least this crossing angle
MAX_FIX_STD = 0.5           # m; snapshot fixes with a larger 1-sigma axis are rejected
MIN_RANGE = 0.25            # m; fix closer than this to a node is unreliable (near field)
CHI2_GATE = 9.0             # EKF bearing gate (normalised innovation squared, ~3 sigma)
FIX_CHI2 = 6.6              # snapshot outlier test for >= 3 nodes (99 %, 1 dof)
ACCEL_STD = 0.4             # m/s^2  constant-velocity process noise (white acceleration)
MANEUVER_GAIN = 6.0         # process noise multiplier while a manoeuvre is detected
NIS_ALPHA = 0.3             # EMA factor of the manoeuvre detector
INIT_VEL_STD = 0.8          # m/s   velocity uncertainty at track start
CONFIRM_UPDATES = 4         # accepted bearings before a track is CONFIRMED
COAST_S = 0.6               # no accepted bearing this long -> COASTING
EXPIRE_S = 3.0              # no accepted bearing this long -> track deleted
MAX_POS_STD = 1.2           # m; covariance larger than this -> track deleted (unsupported)
REINIT_MISSES = 8           # consecutive gated-out bearings that trigger a re-initialisation
MAX_SPEED = 3.0             # m/s; velocity is clamped to this

# ------------------------------- visualisation -------------------------------------
TRAIL_S = 8.0               # seconds of track history drawn
PLOT_FPS = 12.0
COLORS = ["tab:red", "tab:blue", "tab:orange", "tab:purple", "tab:brown", "tab:cyan"]


def rot(deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return ((c, -s), (s, c))
