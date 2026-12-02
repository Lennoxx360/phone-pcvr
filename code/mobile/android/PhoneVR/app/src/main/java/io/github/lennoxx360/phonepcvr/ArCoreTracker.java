/* (C)2026 */
package io.github.lennoxx360.phonepcvr;

import android.app.Activity;
import android.content.Context;
import android.graphics.ImageFormat;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.opengl.GLES11Ext;
import android.opengl.GLES20;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.PowerManager;
import android.os.SystemClock;
import android.util.Log;
import android.util.Range;
import android.util.Size;
import android.view.Surface;
import com.google.ar.core.ArCoreApk;
import com.google.ar.core.Camera;
import com.google.ar.core.CameraIntrinsics;
import com.google.ar.core.Config;
import com.google.ar.core.Frame;
import com.google.ar.core.ImageMetadata;
import com.google.ar.core.Pose;
import com.google.ar.core.Session;
import com.google.ar.core.SharedCamera;
import com.google.ar.core.TrackingFailureReason;
import com.google.ar.core.TrackingState;
import com.google.ar.core.exceptions.NotYetAvailableException;
import com.google.ar.core.exceptions.ResourceExhaustedException;
import com.google.ar.core.exceptions.UnavailableException;
import com.google.ar.core.exceptions.UnavailableUserDeclinedInstallationException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;

/**
 * Runs an ARCore session next to the Cardboard head tracker and reports its pose.
 *
 * <p>Its pose feeds the native pose fusion (position) and the hand tracker. Threading: {@link
 * #resume}, {@link #pause} and {@link #close} run on the UI thread; the {@code onSurface*} and
 * {@link #onDrawFrame} calls run on the GLSurfaceView render thread. The activity must pause the
 * GLSurfaceView before calling {@link #pause}, so update() never races with pause().
 */
public class ArCoreTracker {
    public interface StatusListener {
        /** Called on the render thread roughly 5 times a second. */
        void onArCoreStatus(String text);
    }

    public interface PoseListener {
        /**
         * Called on the render thread once per new ARCore camera frame. Pose is the
         * display-oriented camera pose (ARCore world from camera, OpenGL convention).
         *
         * @param timestampNs capture time on the CLOCK_BOOTTIME base (elapsedRealtimeNanos)
         */
        void onArCorePose(
                long timestampNs, boolean tracking, float[] translation, float[] rotation);
    }

    private static final String TAG = "PVR-ARCore";
    private static final long STATUS_INTERVAL_NS = 200_000_000L;
    private static final long LOG_INTERVAL_NS = 1_000_000_000L;

    private final Activity activity;
    private final StatusListener listener;
    private final PoseListener poseListener;
    private volatile HandTracker handTracker;

    public void setHandTracker(HandTracker tracker) {
        handTracker = tracker;
        if (tracker != null) tracker.setMatchStats(this::lastMatchDeltaMs);
    }

    private volatile Session session;
    private Session textureBoundSession;
    private boolean installRequested;
    private volatile String unavailableReason;

    // Why ARCore isn't tracking right now (e.g. "INSUFFICIENT_LIGHT"), or null while tracking.
    private volatile String failureReason;

    public String getFailureReason() {
        return failureReason;
    }

    // ---- Shared camera (hands get their own stream) ----
    // With hand tracking on, the app opens the camera itself (ARCore Shared Camera API) and builds
    // one capture session holding ARCore's streams plus a separate higher-resolution YUV stream for
    // MediaPipe. ARCore's own 640x480 CPU image (which hands used to get, halved to 320x240) is no
    // longer touched. Same physical camera: same 76x60 deg view, frame rate and exposure.
    // Shared mode is also used without the hands stream, just to force stabilisation off.
    private boolean wantHandStream = false;
    private boolean wantNoStabilization = false;
    // Flashlight on while tracking (dark rooms, small ultrawide sensors). Needs the app to own
    // the camera: Android refuses the torch while ARCore holds it.
    private boolean wantTorch = false;
    // Experiment: the hands stream comes from the ultrawide lens (much wider view) while ARCore
    // keeps the lens it picked. Only possible when the ultrawide is a lens of ARCore's (logical)
    // camera. (Feeding ARCore itself the ultrawide was tried: it assumes its own lens model and
    // position ran away, ~15 m in 15 s.)
    private boolean wantUltrawide = false;
    private volatile String ultrawidePhysicalId; // ultrawide lens of ARCore's logical camera
    private float[]
            ultrawideK; // hands stream intrinsics fx fy cx cy w h, in ARCore CPU-image units
    private boolean sharedMode = false; // decided when the session is created
    private float[] ultrawideDist; // lens distortion k1 k2 k3 p1 p2, or null
    // Where the ultrawide lens sits relative to ARCore's lens, in ARCore's camera axes (m).
    private volatile float[] ultrawideOffsetCam;
    // The camera undistorts the ultrawide stream itself (then the landmarks need no correction).
    private volatile boolean ultrawideCorrected = false;
    private boolean ultrawideResultLogged = false;
    // The ultrawide sees ~3x the area, so hands get fewer pixels: allow a bigger stream.
    private static final int HAND_STREAM_MAX_WIDTH_ULTRAWIDE = 1280; // 1440 cost +4 ms, no gain
    private boolean sharedHandStream = false; // decided when the session is created
    private boolean stabilizationLogged = false;
    private SharedCamera sharedCamera;
    private String cameraId;
    private HandlerThread cameraThread;
    private Handler cameraHandler;
    private ImageReader handReader;
    private volatile CameraDevice cameraDevice;
    private volatile CameraCaptureSession captureSession;
    private volatile boolean cameraOpening = false;
    private Size handSize;
    private int arCpuWidth; // ARCore CPU image size, which getImageIntrinsics() refers to
    private static final int HAND_STREAM_MAX_WIDTH = 1280;

    /**
     * Render thread (glView.queueEvent), so it can't race with session.update(). Switches between
     * ARCore owning the camera and the shared mode with the hands' own stream by recreating the
     * ARCore session; 6DoF re-acquires (a few seconds of "6DoF resuming").
     */
    public void setCameraMode(boolean handStream) {
        Session s = session;
        wantHandStream = handStream;
        if (s == null) return; // used when the session is created
        boolean shared = handStream || wantNoStabilization || wantTorch;
        if (sharedMode == shared && sharedHandStream == handStream) return;
        Log.i(
                TAG,
                "switching camera mode to "
                        + (shared
                                ? (handStream ? "shared (hands HD stream)" : "shared (no hands)")
                                : "ARCore only"));
        s.pause();
        if (sharedMode) tearDownSharedCamera();
        session = null;
        s.close();
        textureBoundSession = null;
        synchronized (this) {
            java.util.Arrays.fill(ringPose, null);
        }
        resume();
    }

    private void tearDownSharedCamera() {
        closeSharedCamera();
        if (handReader != null) handReader.close();
        handReader = null;
        if (cameraThread != null) cameraThread.quitSafely();
        cameraThread = null;
        cameraHandler = null;
        sharedCamera = null;
    }

    /** UI thread, before the first resume(): give hands their own camera stream. */
    public void setSharedCameraForHands(boolean on) {
        wantHandStream = on;
    }

    /** UI thread, before the first resume(): open the camera ourselves with OIS/EIS forced off. */
    public void setForceNoStabilization(boolean on) {
        wantNoStabilization = on;
    }

    /** UI thread, before the first resume(): experiment, hands use the ultrawide lens. */
    public void setForceUltrawide(boolean on) {
        wantUltrawide = on;
    }

    /** UI thread, before the first resume(): keep the flashlight on while tracking. */
    public void setTorch(boolean on) {
        wantTorch = on;
    }

    /** Size of the hands' own stream, or null when hands use ARCore's CPU image. */
    public Size handStreamSize() {
        return sharedMode && sharedHandStream ? handSize : null;
    }

    // Recent ARCore physical-camera poses by camera timestamp, for matching hand frames (render
    // thread writes, camera/hand threads read).
    private static final int POSE_RING = 32;
    private final long[] ringTs = new long[POSE_RING];
    private final float[][] ringPose = new float[POSE_RING][];
    private final float[][] ringIntrinsics = new float[POSE_RING][];
    private final boolean[] ringTracking = new boolean[POSE_RING];
    private int ringNext = 0;

    private synchronized void recordPose(
            long ts, float[] pose, float[] intrinsics, boolean tracking) {
        ringTs[ringNext] = ts;
        ringPose[ringNext] = pose;
        ringIntrinsics[ringNext] = intrinsics;
        ringTracking[ringNext] = tracking;
        ringNext = (ringNext + 1) % POSE_RING;
    }

    /**
     * Pose (tx..qw) of the ARCore frame captured at cameraTs, or null if ARCore hasn't processed it
     * (yet) or wasn't tracking. out[0] gets ARCore's intrinsics for its CPU image.
     */
    synchronized float[] poseAt(long cameraTs, float[][] intrinsicsOut, boolean finalTry) {
        // Interpolate between the tracked ARCore frames just before and after the hand frame.
        // (In shared mode ARCore's frame timestamps don't match the camera frames 1:1, so an
        // exact match basically never happens.) Before ARCore has passed the hand frame,
        // return null so the caller waits; on the final try, take the nearest within 60 ms.
        int before = -1, after = -1;
        for (int i = 0; i < POSE_RING; i++) {
            if (ringPose[i] == null || !ringTracking[i]) continue;
            if (ringTs[i] <= cameraTs && (before < 0 || ringTs[i] > ringTs[before])) before = i;
            if (ringTs[i] >= cameraTs && (after < 0 || ringTs[i] < ringTs[after])) after = i;
        }
        int nearest =
                before < 0
                        ? after
                        : after < 0
                                ? before
                                : (cameraTs - ringTs[before] <= ringTs[after] - cameraTs
                                        ? before
                                        : after);
        if (nearest >= 0) lastMatchDeltaNs = cameraTs - ringTs[nearest];
        if (before >= 0 && after >= 0 && ringTs[after] - ringTs[before] <= 100_000_000L) {
            intrinsicsOut[0] = ringIntrinsics[before];
            if (after == before) return ringPose[before];
            float t = (cameraTs - ringTs[before]) / (float) (ringTs[after] - ringTs[before]);
            return lerpPose(ringPose[before], ringPose[after], t);
        }
        if (!finalTry || nearest < 0 || Math.abs(cameraTs - ringTs[nearest]) > 60_000_000L) {
            return null;
        }
        intrinsicsOut[0] = ringIntrinsics[nearest];
        return ringPose[nearest];
    }

    private volatile long lastMatchDeltaNs = 0;

    // Once per session: the stabilisation the camera actually used for ARCore's frames
    // (camera2 values: 0 = off, 1 = on), so testers' logs show whether OIS/EIS was active.
    private void logStabilization(Frame frame) {
        String ois = "?", eis = "?";
        try {
            ImageMetadata m = frame.getImageMetadata();
            try {
                ois = String.valueOf(m.getByte(ImageMetadata.LENS_OPTICAL_STABILIZATION_MODE));
            } catch (Exception ignored) {
            }
            try {
                eis = String.valueOf(m.getByte(ImageMetadata.CONTROL_VIDEO_STABILIZATION_MODE));
            } catch (Exception ignored) {
            }
        } catch (Exception ignored) {
        }
        Log.i(
                TAG,
                "camera stabilisation in use: OIS "
                        + ois
                        + ", EIS "
                        + eis
                        + " ("
                        + (sharedMode ? "app-opened camera, forced off" : "ARCore-opened camera")
                        + ", "
                        + android.os.Build.MODEL
                        + ")");
    }

    /** Hand frame time minus the nearest ARCore frame time at the last lookup (ms). */
    float lastMatchDeltaMs() {
        return lastMatchDeltaNs / 1e6f;
    }

    // tx ty tz qx qy qz qw: linear position, normalised linear rotation (fine within 100 ms).
    private static float[] lerpPose(float[] a, float[] b, float t) {
        float[] o = new float[7];
        for (int i = 0; i < 3; i++) o[i] = a[i] + t * (b[i] - a[i]);
        float dot = a[3] * b[3] + a[4] * b[4] + a[5] * b[5] + a[6] * b[6];
        float sign = dot < 0 ? -1f : 1f;
        float n = 0;
        for (int i = 3; i < 7; i++) {
            o[i] = a[i] + t * (sign * b[i] - a[i]);
            n += o[i] * o[i];
        }
        n = (float) Math.sqrt(n);
        for (int i = 3; i < 7; i++) o[i] /= n;
        return o;
    }

    private int cameraTexture = 0;
    private int displayRotation = -1;
    private int displayWidth;
    private int displayHeight;

    // Render-thread state for the status readout.
    private long lastCameraTimestampNs;
    private long lastStatusNs;
    private long lastLogNs;
    private int cameraFramesSinceStatus;
    private float cameraFps;
    private float[] startPosition;
    private final StringBuilder sharedDeltas = new StringBuilder();
    private int sharedDeltasLogged = 0;

    public ArCoreTracker(Activity activity, StatusListener listener, PoseListener poseListener) {
        this.activity = activity;
        this.listener = listener;
        this.poseListener = poseListener;
    }

    // Switched off by the user (settings menu): camera closed, tracking falls back to 3DoF.
    private volatile boolean userDisabled = false;
    private boolean disableReported = false;

    /** UI thread, before the first resume(): start with ARCore off. */
    public void setInitiallyEnabled(boolean enabled) {
        userDisabled = !enabled;
    }

    /** Render thread (glView.queueEvent), so it can't race with session.update(). */
    public void setEnabled(boolean enabled) {
        if (enabled == !userDisabled) return;
        if (enabled) {
            userDisabled = false;
            resume();
        } else {
            userDisabled = true;
            disableReported = false;
            pause();
        }
    }

    /** UI thread. Creates the session on first call (may ask to install ARCore) and resumes it. */
    public void resume() {
        if (userDisabled) return;
        if (session == null) {
            try {
                ArCoreApk.Availability availability =
                        ArCoreApk.getInstance().checkAvailability(activity);
                if (availability.isUnsupported()) {
                    setUnavailable("this phone does not support ARCore (3DoF only)");
                    return;
                }
                switch (ArCoreApk.getInstance().requestInstall(activity, !installRequested)) {
                    case INSTALL_REQUESTED:
                        // ARCore install/update screen is showing; we get onResume() again after.
                        installRequested = true;
                        return;
                    case INSTALLED:
                        break;
                }
                sharedHandStream = wantHandStream;
                sharedMode = wantHandStream || wantNoStabilization || wantTorch;
                stabilizationLogged = false;
                Session newSession =
                        sharedMode
                                ? new Session(activity, EnumSet.of(Session.Feature.SHARED_CAMERA))
                                : new Session(activity);
                Config config = new Config(newSession);
                // Never block the render loop waiting for a camera frame (camera runs at ~30 fps).
                config.setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE);
                config.setFocusMode(Config.FocusMode.FIXED);
                config.setPlaneFindingMode(Config.PlaneFindingMode.DISABLED);
                config.setLightEstimationMode(Config.LightEstimationMode.DISABLED);
                newSession.configure(config);
                session = newSession;
                unavailableReason = null;
                if (sharedMode) setUpSharedCamera(newSession);
            } catch (UnavailableUserDeclinedInstallationException e) {
                setUnavailable("ARCore install was declined (3DoF only)");
                return;
            } catch (UnavailableException e) {
                setUnavailable("ARCore unavailable: " + e.getClass().getSimpleName());
                return;
            } catch (RuntimeException e) {
                setUnavailable("ARCore failed to start: " + e.getMessage());
                return;
            }
        }
        if (sharedMode) {
            openSharedCamera(); // session.resume() follows once the capture session is running
            return;
        }
        try {
            session.resume();
        } catch (Exception e) {
            // Usually CameraNotAvailableException: another app holds the camera.
            setUnavailable("ARCore camera unavailable: " + e.getClass().getSimpleName());
        }
    }

    // ---- Shared camera setup (UI thread) and lifecycle (camera thread) ----

    private void setUpSharedCamera(Session s) {
        sharedCamera = s.getSharedCamera();
        cameraId = s.getCameraConfig().getCameraId();
        arCpuWidth = s.getCameraConfig().getImageSize().getWidth();
        Size cpu = s.getCameraConfig().getImageSize();
        logCameras(s);
        ultrawidePhysicalId = null;
        ultrawideK = null;
        ultrawideOffsetCam = null;
        if (wantUltrawide && sharedHandStream) pickUltrawide();
        handSize =
                ultrawidePhysicalId != null
                        ? pickHandStreamSize(
                                ultrawidePhysicalId, cpu, HAND_STREAM_MAX_WIDTH_ULTRAWIDE)
                        : pickHandStreamSize(cameraId, cpu, HAND_STREAM_MAX_WIDTH);
        if (ultrawidePhysicalId != null) ultrawideK = ultrawideIntrinsics(cpu);
        cameraThread = new HandlerThread("PVR-Camera");
        cameraThread.start();
        cameraHandler = new Handler(cameraThread.getLooper());
        if (sharedHandStream) {
            handReader =
                    ImageReader.newInstance(
                            handSize.getWidth(), handSize.getHeight(), ImageFormat.YUV_420_888, 3);
            handReader.setOnImageAvailableListener(this::onHandImage, cameraHandler);
            sharedCamera.setAppSurfaces(cameraId, Arrays.asList(handReader.getSurface()));
        } else {
            sharedCamera.setAppSurfaces(cameraId, new ArrayList<>());
        }
        Log.i(
                TAG,
                "shared camera "
                        + cameraId
                        + ": ARCore CPU image "
                        + cpu
                        + ", hands stream "
                        + (sharedHandStream ? handSize : "none")
                        + ", OIS modes available "
                        + availableOisModes()
                        + ", texture "
                        + s.getCameraConfig().getTextureSize()
                        + ", fps "
                        + s.getCameraConfig().getFpsRange());
    }

    // Every camera the app can see, and which one ARCore picked, so testers' logs show the options.
    private void logCameras(Session s) {
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            StringBuilder sb = new StringBuilder("ARCore picked camera " + cameraId + ";");
            for (com.google.ar.core.CameraConfig c :
                    s.getSupportedCameraConfigs(new com.google.ar.core.CameraConfigFilter(s))) {
                sb.append(" config(")
                        .append(c.getCameraId())
                        .append(' ')
                        .append(c.getImageSize())
                        .append(')');
            }
            for (String id : cm.getCameraIdList()) {
                sb.append(" | ").append(describeCamera(cm, id));
                if (android.os.Build.VERSION.SDK_INT >= 28) {
                    for (String ph : cm.getCameraCharacteristics(id).getPhysicalCameraIds())
                        sb.append(" [lens ").append(describeCamera(cm, ph)).append(']');
                }
            }
            Log.i(TAG, "cameras: " + sb);
        } catch (Exception e) {
            Log.w(TAG, "couldn't list cameras", e);
        }
    }

    private static String describeCamera(CameraManager cm, String id) throws Exception {
        CameraCharacteristics c = cm.getCameraCharacteristics(id);
        Integer facing = c.get(CameraCharacteristics.LENS_FACING);
        return id
                + (facing == null
                        ? ""
                        : facing == CameraCharacteristics.LENS_FACING_BACK
                                ? " back"
                                : facing == CameraCharacteristics.LENS_FACING_FRONT
                                        ? " front"
                                        : " ext")
                + " f="
                + Arrays.toString(c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS))
                + " sensor="
                + c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
    }

    private static float minFocal(CameraCharacteristics c) {
        float[] f = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
        float m = Float.MAX_VALUE;
        if (f != null) for (float v : f) m = Math.min(m, v);
        return m;
    }

    // Widest lens of ARCore's own (logical) camera, so the hands stream can come from it in the
    // same capture session.
    private void pickUltrawide() {
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            CameraCharacteristics arChars = cm.getCameraCharacteristics(cameraId);
            float best = minFocal(arChars);
            if (android.os.Build.VERSION.SDK_INT >= 28) {
                for (String ph : arChars.getPhysicalCameraIds()) {
                    float f = minFocal(cm.getCameraCharacteristics(ph));
                    if (f < best - 0.05f) {
                        best = f;
                        ultrawidePhysicalId = ph;
                    }
                }
            }
            Log.i(
                    TAG,
                    "hands ultrawide: "
                            + (ultrawidePhysicalId != null
                                    ? "lens " + ultrawidePhysicalId + " of camera " + cameraId
                                    : "no wider lens inside camera "
                                            + cameraId
                                            + ", hands stay on it")
                            + " (f="
                            + best
                            + " mm, ARCore's f="
                            + minFocal(arChars)
                            + " mm)");
        } catch (Exception e) {
            Log.w(TAG, "hands ultrawide: couldn't pick a lens", e);
        }
    }

    // Ultrawide intrinsics for the hands stream, divided by the stream/ARCore-CPU-image scale
    // that HandTracker multiplies in. From the lens calibration when the phone publishes one,
    // else from focal length and sensor size (principal point at the centre).
    private float[] ultrawideIntrinsics(Size cpu) {
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            CameraCharacteristics c = cm.getCameraCharacteristics(ultrawidePhysicalId);
            android.graphics.Rect arr = c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
            float aw = arr.width(), ah = arr.height();
            float sw = handSize.getWidth(), sh = handSize.getHeight();
            // The stream is the centred crop of the active array with the stream's aspect ratio.
            float cropW = aw, cropH = ah;
            if (sw / sh > aw / ah) cropH = aw * sh / sw;
            else cropW = ah * sw / sh;
            float sc = sw / cropW, ox = (aw - cropW) / 2, oy = (ah - cropH) / 2;
            float fx, fy, cx, cy;
            String source;
            float[] k =
                    android.os.Build.VERSION.SDK_INT >= 23
                            ? c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
                            : null;
            if (k != null && k.length >= 4 && k[0] > 0) {
                fx = k[0] * sc;
                fy = k[1] * sc;
                cx = (k[2] - ox) * sc;
                cy = (k[3] - oy) * sc;
                source = "lens calibration";
            } else {
                android.util.SizeF phys = c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
                Size pix = c.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
                float pxPerMm = pix.getWidth() / phys.getWidth();
                fx = fy = minFocal(c) * pxPerMm * sc;
                cx = sw / 2;
                cy = sh / 2;
                source = "focal length";
            }
            float[] t =
                    android.os.Build.VERSION.SDK_INT >= 23
                            ? c.get(CameraCharacteristics.LENS_POSE_TRANSLATION)
                            : null;
            Log.i(
                    TAG,
                    String.format(
                            java.util.Locale.US,
                            "hands ultrawide intrinsics (%s) at %dx%d: fx %.1f fy %.1f cx %.1f cy"
                                    + " %.1f, horizontal view %.0f deg, lens position %s m",
                            source,
                            (int) sw,
                            (int) sh,
                            fx,
                            fy,
                            cx,
                            cy,
                            Math.toDegrees(2 * Math.atan(sw / 2 / fx)),
                            Arrays.toString(t)));
            ultrawideDist =
                    android.os.Build.VERSION.SDK_INT >= 28
                            ? c.get(CameraCharacteristics.LENS_DISTORTION)
                            : null;
            int[] corr =
                    android.os.Build.VERSION.SDK_INT >= 28
                            ? c.get(CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES)
                            : null;
            Log.i(
                    TAG,
                    "hands ultrawide distortion "
                            + Arrays.toString(ultrawideDist)
                            + ", camera correction modes "
                            + Arrays.toString(corr));
            ultrawideOffsetCam = lensOffsetInCamera(cm, c, t);
            float div = sw / cpu.getWidth();
            return new float[] {
                fx / div, fy / div, cx / div, cy / div, cpu.getWidth(), cpu.getHeight()
            };
        } catch (Exception e) {
            Log.w(TAG, "hands ultrawide: no intrinsics, staying on ARCore's lens", e);
            ultrawidePhysicalId = null;
            return null;
        }
    }

    private String availableOisModes() {
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            return Arrays.toString(
                    cm.getCameraCharacteristics(cameraId)
                            .get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION));
        } catch (Exception e) {
            return "unknown";
        }
    }

    // Largest YUV size with ARCore's CPU-image aspect ratio (so its intrinsics scale exactly), at
    // most HAND_STREAM_MAX_WIDTH wide.
    private Size pickHandStreamSize(String id, Size cpu, int maxWidth) {
        Size best = cpu;
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            StreamConfigurationMap map =
                    cm.getCameraCharacteristics(id)
                            .get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            float aspect = cpu.getWidth() / (float) cpu.getHeight();
            for (Size sz : map.getOutputSizes(ImageFormat.YUV_420_888)) {
                float a = sz.getWidth() / (float) sz.getHeight();
                if (Math.abs(a - aspect) > 0.01f || sz.getWidth() > maxWidth) continue;
                if (sz.getWidth() > best.getWidth()) best = sz;
            }
        } catch (Exception e) {
            Log.w(TAG, "couldn't list camera sizes, hands use " + cpu, e);
        }
        return best;
    }

    private void openSharedCamera() {
        if (cameraDevice != null || cameraOpening || sharedCamera == null) return;
        cameraOpening = true;
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            cm.openCamera(
                    cameraId,
                    sharedCamera.createARDeviceStateCallback(deviceCallback, cameraHandler),
                    cameraHandler);
        } catch (SecurityException | android.hardware.camera2.CameraAccessException e) {
            cameraOpening = false;
            setUnavailable("camera open failed: " + e.getClass().getSimpleName());
        }
    }

    private final CameraDevice.StateCallback deviceCallback =
            new CameraDevice.StateCallback() {
                @Override
                public void onOpened(CameraDevice device) {
                    cameraDevice = device;
                    cameraOpening = false;
                    createCaptureSession(device);
                }

                @Override
                public void onDisconnected(CameraDevice device) {
                    device.close();
                    cameraDevice = null;
                    cameraOpening = false;
                }

                @Override
                public void onError(CameraDevice device, int error) {
                    Log.w(TAG, "camera error " + error);
                    device.close();
                    cameraDevice = null;
                    cameraOpening = false;
                }
            };

    // Camera thread. ARCore's streams from the camera ARCore picked; with the ultrawide
    // experiment the hands stream from the ultrawide lens of that same camera.
    private void createCaptureSession(CameraDevice device) {
        try {
            List<Surface> surfaces = new ArrayList<>(sharedCamera.getArCoreSurfaces());
            if (handReader != null) surfaces.add(handReader.getSurface());
            CameraCaptureSession.StateCallback cb =
                    sharedCamera.createARSessionStateCallback(sessionCallback, cameraHandler);
            String uw = ultrawidePhysicalId;
            if (uw != null && handReader != null && android.os.Build.VERSION.SDK_INT >= 28) {
                List<OutputConfiguration> outs = new ArrayList<>();
                for (Surface sf : sharedCamera.getArCoreSurfaces())
                    outs.add(new OutputConfiguration(sf));
                OutputConfiguration hands = new OutputConfiguration(handReader.getSurface());
                hands.setPhysicalCameraId(uw);
                outs.add(hands);
                device.createCaptureSessionByOutputConfigurations(outs, cb, cameraHandler);
            } else {
                device.createCaptureSession(surfaces, cb, cameraHandler);
            }
        } catch (Exception e) {
            setUnavailable("camera session failed: " + e.getMessage());
        }
    }

    private final CameraCaptureSession.StateCallback sessionCallback =
            new CameraCaptureSession.StateCallback() {
                @Override
                public void onConfigured(CameraCaptureSession cs) {
                    captureSession = cs;
                    CameraDevice device = cameraDevice;
                    Session s = session;
                    if (device == null || s == null) return;
                    try {
                        String uw = ultrawidePhysicalId;
                        CaptureRequest.Builder b =
                                uw != null && android.os.Build.VERSION.SDK_INT >= 28
                                        ? device.createCaptureRequest(
                                                CameraDevice.TEMPLATE_PREVIEW,
                                                java.util.Collections.singleton(uw))
                                        : device.createCaptureRequest(
                                                CameraDevice.TEMPLATE_PREVIEW);
                        if (uw != null && android.os.Build.VERSION.SDK_INT >= 28) {
                            // Undistorted ultrawide images: straight lines stay straight, so
                            // MediaPipe sees normal hands and the lens maths is a plain pinhole.
                            try {
                                b.setPhysicalCameraKey(
                                        CaptureRequest.DISTORTION_CORRECTION_MODE,
                                        CaptureRequest.DISTORTION_CORRECTION_MODE_HIGH_QUALITY,
                                        uw);
                            } catch (Exception e) {
                                Log.w(TAG, "hands ultrawide: can't request lens correction", e);
                            }
                        }
                        for (Surface surface : sharedCamera.getArCoreSurfaces())
                            b.addTarget(surface);
                        if (handReader != null) b.addTarget(handReader.getSurface());
                        // What ARCore needs for tracking: no stabilisation (it would move the image
                        // under ARCore's lens model), fixed focus, ARCore's frame rate.
                        b.set(
                                CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                                CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
                        b.set(
                                CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                                CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF);
                        b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF);
                        Float hyperfocal = hyperfocalDiopters();
                        if (hyperfocal != null)
                            b.set(CaptureRequest.LENS_FOCUS_DISTANCE, hyperfocal);
                        if (wantTorch) {
                            // Torch needs plain auto-exposure (not an auto-flash mode).
                            b.set(
                                    CaptureRequest.CONTROL_AE_MODE,
                                    CaptureRequest.CONTROL_AE_MODE_ON);
                            b.set(CaptureRequest.FLASH_MODE, CaptureRequest.FLASH_MODE_TORCH);
                            Log.i(
                                    TAG,
                                    "flashlight on for tracking (flash unit: " + hasFlash() + ")");
                        }
                        Range<Integer> fps = s.getCameraConfig().getFpsRange();
                        if (fps != null) b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, fps);
                        ourRequest = b.build();
                        torchRestores = 0;
                        torchCheckNs = 0;
                        cs.setRepeatingRequest(ourRequest, resultCallback, cameraHandler);
                        s.resume();
                        Log.i(TAG, "shared camera running, ARCore resumed");
                    } catch (Exception e) {
                        setUnavailable("shared camera start failed: " + e.getMessage());
                    }
                }

                @Override
                public void onConfigureFailed(CameraCaptureSession cs) {
                    CameraDevice device = cameraDevice;
                    if (ultrawidePhysicalId != null && device != null) {
                        // The phone can't mix lenses in one session: hands back on ARCore's lens.
                        // (The stream size was chosen for the ultrawide; ARCore's lens offers the
                        // same 4:3 sizes on the phones seen so far.)
                        Log.w(
                                TAG,
                                "hands ultrawide: phone refused the mixed-lens session, retrying"
                                        + " without it");
                        ultrawidePhysicalId = null;
                        ultrawideK = null;
                        ultrawideOffsetCam = null;
                        createCaptureSession(device);
                        return;
                    }
                    setUnavailable(
                            "camera configuration failed (hands stream "
                                    + (handReader != null ? handSize : "none")
                                    + ")");
                }
            };

    // Our repeating request (torch, OIS off, focus), kept to put it back if it gets lost.
    private volatile CaptureRequest ourRequest;
    private int torchRestores;
    private long torchCheckNs;

    // Camera thread: re-issue our repeating request (e.g. the torch went off).
    private void restoreOurRequest(String why) {
        CameraCaptureSession cs = captureSession;
        CaptureRequest req = ourRequest;
        if (cs == null || req == null || torchRestores >= 20) return;
        torchRestores++;
        Log.w(TAG, "flashlight: " + why + ", turning it back on (" + torchRestores + ")");
        try {
            cs.setRepeatingRequest(req, resultCallback, cameraHandler);
        } catch (Exception e) {
            Log.w(TAG, "flashlight: can't restore the camera request", e);
        }
    }

    // Keeps the torch on (another request replacing ours, or the camera dropping the torch) and
    // reads back whether the camera really undistorts the ultrawide stream.
    private final CameraCaptureSession.CaptureCallback resultCallback =
            new CameraCaptureSession.CaptureCallback() {
                @Override
                public void onCaptureSequenceCompleted(
                        CameraCaptureSession session, int sequenceId, long frameNumber) {
                    // Only happens when our repeating request was replaced by another one.
                    if (session == captureSession) {
                        Log.w(
                                TAG,
                                "camera request replaced by another one at frame " + frameNumber);
                        if (wantTorch) restoreOurRequest("camera request was replaced");
                    }
                }

                @Override
                public void onCaptureCompleted(
                        CameraCaptureSession session,
                        CaptureRequest request,
                        android.hardware.camera2.TotalCaptureResult result) {
                    if (wantTorch) checkTorch(result);
                    String uw = ultrawidePhysicalId;
                    if (uw == null || android.os.Build.VERSION.SDK_INT < 28) return;
                    android.hardware.camera2.CaptureResult r =
                            result.getPhysicalCameraResults().get(uw);
                    Integer mode =
                            r == null
                                    ? null
                                    : r.get(
                                            android.hardware.camera2.CaptureResult
                                                    .DISTORTION_CORRECTION_MODE);
                    ultrawideCorrected = mode != null && mode != 0;
                    if (!ultrawideResultLogged) {
                        ultrawideResultLogged = true;
                        Log.i(
                                TAG,
                                "hands ultrawide: camera lens correction "
                                        + (mode == null ? "unknown" : mode)
                                        + (ultrawideCorrected
                                                ? " (on, landmarks used as-is)"
                                                : " (off, landmarks undistorted in software)"));
                    }
                }
            };

    private Boolean hasFlash() {
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            return cm.getCameraCharacteristics(cameraId)
                    .get(CameraCharacteristics.FLASH_INFO_AVAILABLE);
        } catch (Exception e) {
            return null;
        }
    }

    private Float hyperfocalDiopters() {
        try {
            CameraManager cm = (CameraManager) activity.getSystemService(Context.CAMERA_SERVICE);
            return cm.getCameraCharacteristics(cameraId)
                    .get(CameraCharacteristics.LENS_INFO_HYPERFOCAL_DISTANCE);
        } catch (Exception e) {
            return null;
        }
    }

    private void closeSharedCamera() {
        CameraCaptureSession cs = captureSession;
        captureSession = null;
        if (cs != null) cs.close();
        CameraDevice d = cameraDevice;
        cameraDevice = null;
        if (d != null) d.close();
    }

    private String handClockLogged = null;

    private long handImageTsToBoot(long ts) {
        long nowBoot = SystemClock.elapsedRealtimeNanos();
        String base;
        long out;
        if (nowBoot - ts >= 0 && nowBoot - ts < 1_000_000_000L) {
            base = "boot clock";
            out = ts;
        } else {
            long nowMono = System.nanoTime();
            if (nowMono - ts >= 0 && nowMono - ts < 1_000_000_000L) {
                base = "monotonic clock (converted)";
                out = ts + (nowBoot - nowMono);
            } else {
                base = "unknown clock (using arrival time)";
                out = nowBoot;
            }
        }
        if (!base.equals(handClockLogged)) {
            handClockLogged = base;
            Log.i(
                    TAG,
                    "hands stream timestamps: " + base + ", age " + (nowBoot - out) / 1e6 + " ms");
        }
        return out;
    }

    // Camera thread: a frame of the hands' own stream.
    private void onHandImage(ImageReader reader) {
        Image image;
        try {
            image = reader.acquireLatestImage();
        } catch (IllegalStateException e) {
            return; // reader closed during a camera-mode switch
        }
        if (image == null) return;
        HandTracker hands = handTracker;
        if (hands == null || !hands.wantsFrame()) {
            image.close();
            return;
        }
        // Matching happens on the boot clock (ARCore's frame timestamps are on it, checked at
        // start); this stream's sensor timestamps may be on the boot or the monotonic clock.
        long bootTs = handImageTsToBoot(image.getTimestamp());
        float scale = handSize.getWidth() / (float) arCpuWidth;
        float[] uwK = ultrawidePhysicalId != null ? ultrawideK : null;
        if (uwK == null) {
            hands.submitShared(image, bootTs, bootTs, scale, this::poseAt);
        } else {
            // ARCore's camera pose moved to the ultrawide lens, with the ultrawide's lens maths.
            hands.submitShared(
                    image,
                    bootTs,
                    bootTs,
                    scale,
                    (ts, kOut, finalTry) -> {
                        float[] pose = poseAt(ts, kOut, finalTry);
                        if (pose == null) return null;
                        kOut[0] = ultrawideHandK(uwK, kOut[0]);
                        return shiftPose(pose, ultrawideOffsetCam);
                    });
        }
    }

    // Ultrawide lens position minus ARCore's lens position (Android sensor coordinates: x right,
    // y towards the top of the phone, z out of the screen), turned into ARCore's physical camera
    // axes (x = image right, y = image up, z = backwards). For a sensor mounted at
    // SENSOR_ORIENTATION degrees, image right is the device direction rotated by that angle:
    // at 90 (usual for back cameras) image right = device down and image up = device right.
    // Camera thread, every frame while the torch is wanted; checks twice a second.
    private void checkTorch(android.hardware.camera2.TotalCaptureResult result) {
        long now = System.nanoTime();
        if (now - torchCheckNs < 500_000_000L) return;
        torchCheckNs = now;
        Integer mode = result.get(android.hardware.camera2.CaptureResult.FLASH_MODE);
        Integer state = result.get(android.hardware.camera2.CaptureResult.FLASH_STATE);
        boolean on =
                (mode == null || mode == CaptureRequest.FLASH_MODE_TORCH)
                        && (state == null
                                || state == android.hardware.camera2.CaptureResult.FLASH_STATE_FIRED
                                || state
                                        == android.hardware.camera2.CaptureResult
                                                .FLASH_STATE_PARTIAL);
        if (!on) restoreOurRequest("light is off (mode " + mode + ", state " + state + ")");
    }

    private float[] lensOffsetInCamera(CameraManager cm, CameraCharacteristics uw, float[] tUw) {
        try {
            if (tUw == null || android.os.Build.VERSION.SDK_INT < 23) return null;
            CameraCharacteristics ar = cm.getCameraCharacteristics(cameraId);
            float[] tAr = ar.get(CameraCharacteristics.LENS_POSE_TRANSLATION);
            Integer refUw =
                    android.os.Build.VERSION.SDK_INT >= 28
                            ? uw.get(CameraCharacteristics.LENS_POSE_REFERENCE)
                            : null;
            float dx = tUw[0] - (tAr != null ? tAr[0] : 0);
            float dy = tUw[1] - (tAr != null ? tAr[1] : 0);
            float dz = tUw[2] - (tAr != null ? tAr[2] : 0);
            if (Math.sqrt(dx * dx + dy * dy + dz * dz) > 0.05) {
                Log.w(TAG, "hands ultrawide: lens offset looks wrong, not used");
                return null;
            }
            Integer orient = ar.get(CameraCharacteristics.SENSOR_ORIENTATION);
            int o = orient == null ? 90 : orient;
            float cx, cy;
            switch (o) {
                case 0:
                    cx = dx;
                    cy = dy;
                    break;
                case 180:
                    cx = -dx;
                    cy = -dy;
                    break;
                case 270:
                    cx = dy;
                    cy = -dx;
                    break;
                default: // 90
                    cx = -dy;
                    cy = dx;
                    break;
            }
            float[] off = {cx, cy, dz};
            Log.i(
                    TAG,
                    "hands ultrawide: lens offset "
                            + Arrays.toString(off)
                            + " m in camera axes (sensor at "
                            + o
                            + " deg, ARCore lens at "
                            + Arrays.toString(tAr)
                            + ", reference "
                            + refUw
                            + ")");
            return off;
        } catch (Exception e) {
            Log.w(TAG, "hands ultrawide: no lens offset", e);
            return null;
        }
    }

    // ARCore camera pose (tx ty tz qx qy qz qw) moved to the ultrawide lens.
    private static float[] shiftPose(float[] pose, float[] offCam) {
        if (offCam == null) return pose;
        float qx = pose[3], qy = pose[4], qz = pose[5], qw = pose[6];
        float vx = offCam[0], vy = offCam[1], vz = offCam[2];
        // v' = v + 2w(q x v) + 2 q x (q x v)
        float tx = 2 * (qy * vz - qz * vy),
                ty = 2 * (qz * vx - qx * vz),
                tz = 2 * (qx * vy - qy * vx);
        float rx = vx + qw * tx + (qy * tz - qz * ty);
        float ry = vy + qw * ty + (qz * tx - qx * tz);
        float rz = vz + qw * tz + (qx * ty - qy * tx);
        float[] out = pose.clone();
        out[0] += rx;
        out[1] += ry;
        out[2] += rz;
        return out;
    }

    // Hands intrinsics for an ultrawide frame (CPU-image units, HandTracker scales them):
    // ultrawide fx fy cx cy w h, then ARCore's own fx fy cx cy (to tell when a hand blocks
    // ARCore's view), then the distortion k1 k2 k3 p1 p2 when the camera didn't correct it.
    private float[] ultrawideHandK(float[] uwK, float[] arK) {
        float[] dist = ultrawideCorrected ? null : ultrawideDist;
        float[] k = new float[dist != null && dist.length >= 5 ? 15 : 10];
        System.arraycopy(uwK, 0, k, 0, 6);
        System.arraycopy(arK, 0, k, 6, 4);
        if (k.length == 15) System.arraycopy(dist, 0, k, 10, 5);
        return k;
    }

    /** UI thread, after the GLSurfaceView has been paused. */
    public void pause() {
        Session s = session;
        if (s != null) s.pause();
        if (sharedMode) closeSharedCamera();
    }

    /** UI thread. */
    public void close() {
        Session s = session;
        session = null;
        if (s != null) s.close();
        if (sharedMode) tearDownSharedCamera();
    }

    /** Render thread. A new GL context means the old camera texture is gone. */
    public void onSurfaceCreated() {
        int[] tex = new int[1];
        GLES20.glGenTextures(1, tex, 0);
        cameraTexture = tex[0];
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTexture);
        GLES20.glTexParameteri(
                GLES11Ext.GL_TEXTURE_EXTERNAL_OES,
                GLES20.GL_TEXTURE_WRAP_S,
                GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glTexParameteri(
                GLES11Ext.GL_TEXTURE_EXTERNAL_OES,
                GLES20.GL_TEXTURE_WRAP_T,
                GLES20.GL_CLAMP_TO_EDGE);
        GLES20.glTexParameteri(
                GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MIN_FILTER, GLES20.GL_LINEAR);
        GLES20.glTexParameteri(
                GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES20.GL_TEXTURE_MAG_FILTER, GLES20.GL_LINEAR);
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, 0);
        textureBoundSession = null;
    }

    /** Render thread. */
    public void onSurfaceChanged(int rotation, int width, int height) {
        displayRotation = rotation;
        displayWidth = width;
        displayHeight = height;
        textureBoundSession = null; // re-apply geometry on the next frame
    }

    /** Render thread, once per rendered frame, before the native renderer runs. */
    public void onDrawFrame() {
        long now = SystemClock.elapsedRealtimeNanos();
        if (userDisabled) {
            if (!disableReported) {
                // Tell the fusion tracking stopped: position freezes, gyro rotation continues.
                disableReported = true;
                poseListener.onArCorePose(now, false, new float[3], new float[] {0, 0, 0, 1});
            }
            if (now - lastStatusNs >= STATUS_INTERVAL_NS) {
                lastStatusNs = now;
                listener.onArCoreStatus("ARCore: OFF (3DoF, camera closed)\n" + thermalLine());
            }
            return;
        }
        Session s = session;
        if (s == null) {
            String reason = unavailableReason;
            if (reason != null && now - lastStatusNs >= STATUS_INTERVAL_NS) {
                lastStatusNs = now;
                listener.onArCoreStatus("ARCore: " + reason + "\n" + thermalLine());
            }
            return;
        }
        if (textureBoundSession != s && cameraTexture != 0) {
            s.setCameraTextureName(cameraTexture);
            if (displayRotation >= 0) {
                s.setDisplayGeometry(displayRotation, displayWidth, displayHeight);
            }
            textureBoundSession = s;
        }

        Frame frame;
        try {
            frame = s.update();
        } catch (Exception e) {
            if (now - lastLogNs >= LOG_INTERVAL_NS) {
                lastLogNs = now;
                Log.w(TAG, "session.update() failed", e);
            }
            return;
        }
        long frameTs = frame.getTimestamp();
        if (sharedMode && sharedDeltasLogged < 20 && frameTs != lastCameraTimestampNs) {
            sharedDeltas.append(' ').append((frameTs - lastCameraTimestampNs) / 100_000L / 10f);
            if (++sharedDeltasLogged == 20) {
                Log.i(TAG, "shared mode ARCore frame intervals (ms):" + sharedDeltas);
            }
        }
        // In shared mode ARCore sometimes delivers frames < 5 ms apart (seen as "60 fps" and
        // absurd turn rates in fusion). Only frames >= 5 ms apart reach fusion.
        boolean newFrame =
                sharedMode
                        ? Math.abs(frameTs - lastCameraTimestampNs) >= 5_000_000L
                        : frameTs != lastCameraTimestampNs;
        if (newFrame && !stabilizationLogged) {
            stabilizationLogged = true;
            logStabilization(frame);
        }
        if (newFrame) {
            lastCameraTimestampNs = frameTs;
            cameraFramesSinceStatus++;
            Camera camera = frame.getCamera();
            Pose pose = camera.getDisplayOrientedPose();
            long captureNs = toBootTimeNs(frame.getTimestamp(), now);
            boolean tracking = camera.getTrackingState() == TrackingState.TRACKING;
            poseListener.onArCorePose(
                    captureNs, tracking, pose.getTranslation(), pose.getRotationQuaternion());

            HandTracker hands = handTracker;
            if (sharedHandStream) {
                // Hands run on their own stream; they look the camera pose up by timestamp.
                if (hands != null && hands.isEnabled()) {
                    CameraIntrinsics k = camera.getImageIntrinsics();
                    float[] f = k.getFocalLength(), c = k.getPrincipalPoint();
                    int[] dim = k.getImageDimensions();
                    Pose cam = camera.getPose(); // physical camera, image axes (not display)
                    float[] t = cam.getTranslation(), q = cam.getRotationQuaternion();
                    recordPose(
                            frame.getTimestamp(),
                            new float[] {t[0], t[1], t[2], q[0], q[1], q[2], q[3]},
                            new float[] {f[0], f[1], c[0], c[1], dim[0], dim[1]},
                            tracking);
                }
            } else if (tracking && hands != null && hands.wantsFrame()) {
                // Legacy: hand tracking reuses ARCore's CPU image (no second stream).
                try {
                    Image image = frame.acquireCameraImage();
                    CameraIntrinsics k = camera.getImageIntrinsics();
                    float[] f = k.getFocalLength(), c = k.getPrincipalPoint();
                    int[] dim = k.getImageDimensions();
                    Pose cam = camera.getPose(); // physical camera, image axes (not display)
                    float[] t = cam.getTranslation(), q = cam.getRotationQuaternion();
                    hands.submit(
                            image,
                            captureNs,
                            new float[] {f[0], f[1], c[0], c[1], dim[0], dim[1]},
                            new float[] {t[0], t[1], t[2], q[0], q[1], q[2], q[3]});
                } catch (NotYetAvailableException | ResourceExhaustedException e) {
                    // No CPU image this frame; try the next one.
                }
            }
        }

        if (now - lastStatusNs < STATUS_INTERVAL_NS) return;
        cameraFps = cameraFramesSinceStatus * 1e9f / (now - lastStatusNs);
        cameraFramesSinceStatus = 0;
        lastStatusNs = now;

        String text = describe(frame.getCamera());
        listener.onArCoreStatus(text);
        if (now - lastLogNs >= LOG_INTERVAL_NS) {
            lastLogNs = now;
            Log.i(TAG, text.replace("\n", " | "));
        }
    }

    private String describe(Camera camera) {
        TrackingState state = camera.getTrackingState();
        TrackingFailureReason why = camera.getTrackingFailureReason();
        failureReason =
                state == TrackingState.TRACKING
                        ? null
                        : (why == TrackingFailureReason.NONE ? state.name() : why.name());
        StringBuilder sb = new StringBuilder();
        sb.append(String.format(Locale.US, "ARCore %s  cam %.0f fps", state, cameraFps));
        if (state != TrackingState.TRACKING) {
            TrackingFailureReason reason = camera.getTrackingFailureReason();
            if (reason != TrackingFailureReason.NONE) sb.append("\nlost: ").append(reason);
        }
        if (state != TrackingState.STOPPED) {
            // Display-oriented pose: OpenGL camera convention (looking down -Z), Y up, metres.
            Pose pose = camera.getDisplayOrientedPose();
            float[] t = pose.getTranslation();
            if (startPosition == null && state == TrackingState.TRACKING) startPosition = t;
            float[] q = pose.getRotationQuaternion(); // x, y, z, w
            sb.append(String.format(Locale.US, "\npos %+.2f %+.2f %+.2f m", t[0], t[1], t[2]));
            sb.append(
                    String.format(
                            Locale.US,
                            "\nyaw %+4.0f  pitch %+3.0f  roll %+4.0f",
                            yawDeg(q),
                            pitchDeg(q),
                            rollDeg(q)));
            if (startPosition != null) {
                float dx = t[0] - startPosition[0];
                float dy = t[1] - startPosition[1];
                float dz = t[2] - startPosition[2];
                sb.append(
                        String.format(
                                Locale.US,
                                "\nmoved %.2f m",
                                (float) Math.sqrt(dx * dx + dy * dy + dz * dz)));
            }
        }
        sb.append('\n').append(thermalLine());
        return sb.toString();
    }

    // ARCore's frame timestamp has no documented time base. On most phones it is the camera
    // sensor time = CLOCK_BOOTTIME; if it doesn't look like that, fall back to "now".
    private boolean timeBaseLogged;

    private long toBootTimeNs(long frameTimestampNs, long nowBootNs) {
        long age = nowBootNs - frameTimestampNs;
        boolean bootTime = age >= 0 && age < 500_000_000L;
        if (!timeBaseLogged) {
            timeBaseLogged = true;
            Log.i(
                    TAG,
                    "frame timestamp age "
                            + age / 1_000_000.0
                            + " ms -> "
                            + (bootTime ? "BOOTTIME base" : "unknown base, using now"));
        }
        return bootTime ? frameTimestampNs : nowBootNs;
    }

    private String thermalLine() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) return "thermal: n/a";
        PowerManager pm = (PowerManager) activity.getSystemService(Context.POWER_SERVICE);
        switch (pm.getCurrentThermalStatus()) {
            case PowerManager.THERMAL_STATUS_NONE:
                return "thermal: ok";
            case PowerManager.THERMAL_STATUS_LIGHT:
                return "thermal: LIGHT";
            case PowerManager.THERMAL_STATUS_MODERATE:
                return "thermal: MODERATE";
            case PowerManager.THERMAL_STATUS_SEVERE:
                return "thermal: SEVERE (throttling)";
            default:
                return "thermal: CRITICAL";
        }
    }

    private void setUnavailable(String reason) {
        unavailableReason = reason;
        Log.w(TAG, reason);
    }

    // Euler angles for display only, Y-up (yaw about Y, pitch about X, roll about Z).
    private static float yawDeg(float[] q) {
        return (float)
                Math.toDegrees(
                        Math.atan2(
                                2 * (q[3] * q[1] + q[0] * q[2]),
                                1 - 2 * (q[0] * q[0] + q[1] * q[1])));
    }

    private static float pitchDeg(float[] q) {
        float s = 2 * (q[3] * q[0] - q[1] * q[2]);
        return (float) Math.toDegrees(Math.asin(Math.max(-1f, Math.min(1f, s))));
    }

    private static float rollDeg(float[] q) {
        return (float)
                Math.toDegrees(
                        Math.atan2(
                                2 * (q[3] * q[2] + q[0] * q[1]),
                                1 - 2 * (q[0] * q[0] + q[2] * q[2])));
    }
}
