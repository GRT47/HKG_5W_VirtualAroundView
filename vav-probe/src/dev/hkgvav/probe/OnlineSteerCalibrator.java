package dev.hkgvav.probe;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.util.Locale;

/**
 * Online pure-Java self-calibrator that continuously learns:
 *  1) Straight-driving steering wheel (SAS11) zero offset, and
 *  2) Low-speed parking effective steering ratio from rear wheel speed differential.
 * Shares zero android.* dependencies so HostTests verifies convergence & gating on the host JVM.
 */
public final class OnlineSteerCalibrator {
    public static final int FORMAT_VERSION = 2;
    public static final double DEFAULT_STEER_RATIO = VavCalibration.STEER_RATIO; // 13.3
    public static final double MIN_STEER_RATIO = 11.0;
    public static final double MAX_STEER_RATIO = 16.0;
    public static final double MIN_OBS_RATIO = 10.5;
    public static final double MAX_OBS_RATIO = 17.0;
    public static final double MAX_SAS_OFFSET_DEG = 6.0;

    public static final double RATIO_PRIOR_WEIGHT = 16.0;
    public static final double RATIO_ALPHA_FLOOR = 0.005;
    public static final double RATIO_HUBER_CAP = 1.0;
    public static final int RATIO_RAMP_SAMPLES = 15;
    public static final int OFFSET_RAMP_SAMPLES = 20;

    private final Object ioLock = new Object();

    private VehicleProfile profile = VehicleProfile.NIRO_EV;
    private double learnedSteerRatio = DEFAULT_STEER_RATIO;
    private int ratioSamples;
    private double learnedSasOffsetDeg = 0.0;
    private int offsetSamples;
    private int modSeq;
    private int savedSeq;

    public synchronized void setVehicleProfile(VehicleProfile p) {
        if (p == null) {
            return;
        }
        this.profile = p;
        if (this.ratioSamples == 0) {
            this.learnedSteerRatio = clamp(p.defaultSteerRatio, MIN_STEER_RATIO, MAX_STEER_RATIO);
        }
    }

    public synchronized VehicleProfile vehicleProfile() {
        return profile;
    }

    public synchronized void onTelemetry(int fn, CanSignals.Snapshot snap) {
        if (fn != CanSignals.FN_WHL_SPD11 || snap == null) {
            return;
        }
        if (!OdometryTracker.isWheelSamplePlausible(snap) || Double.isNaN(snap.sasDeg)) {
            return;
        }
        double vKph = 0.5 * (snap.whlRl + snap.whlRr);
        if (vKph < 1.05) {
            return;
        }

        double deltaWhlDeg = Math.toDegrees(Math.atan(
                (profile.wheelbaseM / profile.effectiveRearTrackM)
                        * ((snap.whlRr - snap.whlRl) / vKph)));

        // 1) Straight-driving SAS zero-offset learning (Drive only, minimal steering motion)
        if (snap.gear == 5
                && vKph >= 6.0 && vKph <= 90.0
                && Math.abs(snap.sasDeg) <= 12.0
                && snap.sasSpd >= 0 && snap.sasSpd <= 8
                && Math.abs(deltaWhlDeg) <= 0.18) {
            double obsOff = snap.sasDeg - effectiveSteerRatio() * deltaWhlDeg;
            if (Math.abs(obsOff) <= 8.0) {
                if (offsetSamples < 100000) {
                    offsetSamples++;
                }
                double alpha = Math.max(0.02, 1.0 / (offsetSamples + 10.0));
                learnedSasOffsetDeg = clamp(
                        learnedSasOffsetDeg + alpha * (obsOff - learnedSasOffsetDeg),
                        -MAX_SAS_OFFSET_DEG, MAX_SAS_OFFSET_DEG);
                modSeq++;
            }
        }

        // 2) Low-speed parking STEER_RATIO learning (excludes highway understeer, whip lag & <1.5 kph braking tail)
        if ((snap.gear == 5 || snap.gear == 7)
                && snap.sasSpd >= 0 && snap.sasSpd <= 20) {
            double sasCorr = snap.sasDeg - effectiveSasOffsetDeg();
            double minRatioVKph = (Math.abs(sasCorr) >= 240.0 && snap.sasSpd <= 16) ? 1.50 : 1.80;
            if (vKph >= minRatioVKph && vKph <= 6.5
                    && Math.abs(sasCorr) >= 180.0
                    && Math.abs(deltaWhlDeg) >= 5.0
                    && (deltaWhlDeg * sasCorr) > 0.0) {
                double latAcc = Math.abs((vKph / 3.6) * ((snap.whlRr - snap.whlRl) / 3.6)
                        / profile.effectiveRearTrackM);
                if (latAcc <= 1.2) {
                    double deltaEff = deltaWhlDeg;
                    if (!Double.isNaN(snap.whlFl) && !Double.isNaN(snap.whlFr)
                            && Math.abs(sasCorr) >= 180.0) {
                        double vFront = 0.5 * (snap.whlFl + snap.whlFr);
                        if (vFront > vKph * 1.02) {
                            double deltaVfVr = VavCalibration.solveAckermannSteerDeg(
                                    vKph, vFront, profile.wheelbaseM, profile.trackM);
                            if (deltaVfVr >= 0.80 * Math.abs(deltaWhlDeg)
                                    && deltaVfVr <= 1.25 * Math.abs(deltaWhlDeg)) {
                                double blendAbs = 0.65 * deltaVfVr + 0.35 * Math.abs(deltaWhlDeg);
                                deltaEff = (deltaWhlDeg >= 0.0) ? blendAbs : -blendAbs;
                            }
                        }
                    }
                    double rObs = sasCorr / deltaEff;
                    if (rObs >= MIN_OBS_RATIO && rObs <= MAX_OBS_RATIO) {
                        if (ratioSamples < 100000) {
                            ratioSamples++;
                        }
                        double alpha = Math.max(RATIO_ALPHA_FLOOR, 1.0 / (ratioSamples + RATIO_PRIOR_WEIGHT));
                        double err = clamp(rObs - learnedSteerRatio, -RATIO_HUBER_CAP, RATIO_HUBER_CAP);
                        learnedSteerRatio = clamp(
                                learnedSteerRatio + alpha * err,
                                MIN_STEER_RATIO, MAX_STEER_RATIO);
                        modSeq++;
                    }
                }
            }
        }
    }

    public synchronized double effectiveSteerRatio() {
        double base = profile.defaultSteerRatio;
        double ramp = Math.min(1.0, ratioSamples / (double) RATIO_RAMP_SAMPLES);
        return base + ramp * (learnedSteerRatio - base);
    }

    public synchronized double effectiveSasOffsetDeg() {
        double ramp = Math.min(1.0, offsetSamples / (double) OFFSET_RAMP_SAMPLES);
        return ramp * learnedSasOffsetDeg;
    }

    public synchronized boolean hasLearnedRatio() {
        return ratioSamples >= 5;
    }

    public synchronized int ratioSamples() {
        return ratioSamples;
    }

    public synchronized int offsetSamples() {
        return offsetSamples;
    }

    public synchronized boolean isDirty() {
        return modSeq != savedSeq;
    }

    public synchronized String summary() {
        return String.format(Locale.US,
                "autoCal sr=%.2f (learned=%.2f n=%d) sasOff=%+.2fdeg (learned=%+.2f n=%d)",
                effectiveSteerRatio(), learnedSteerRatio, ratioSamples,
                effectiveSasOffsetDeg(), learnedSasOffsetDeg, offsetSamples);
    }

    public boolean loadFromFile(File f) {
        if (f == null || !f.isFile()) {
            return false;
        }
        synchronized (ioLock) {
            int fileVersion = 1;
            double sr;
            synchronized (this) {
                sr = profile.defaultSteerRatio;
            }
            int rSamp = 0;
            double off = 0.0;
            int oSamp = 0;
            boolean hasAny = false;
            BufferedReader br = null;
            try {
                br = new BufferedReader(new InputStreamReader(new FileInputStream(f), "US-ASCII"));
                String line;
                while ((line = br.readLine()) != null) {
                    int eq = line.indexOf('=');
                    if (eq <= 0) continue;
                    String k = line.substring(0, eq).trim();
                    String v = line.substring(eq + 1).trim();
                    if ("v".equals(k)) {
                        fileVersion = Integer.parseInt(v);
                    } else if ("steer_ratio".equals(k)) {
                        sr = clamp(Double.parseDouble(v), MIN_STEER_RATIO, MAX_STEER_RATIO);
                        hasAny = true;
                    } else if ("ratio_samples".equals(k)) {
                        rSamp = Math.max(0, Math.min(100000, Integer.parseInt(v)));
                        hasAny = true;
                    } else if ("sas_offset_deg".equals(k)) {
                        off = clamp(Double.parseDouble(v), -MAX_SAS_OFFSET_DEG, MAX_SAS_OFFSET_DEG);
                        hasAny = true;
                    } else if ("offset_samples".equals(k)) {
                        oSamp = Math.max(0, Math.min(100000, Integer.parseInt(v)));
                        hasAny = true;
                    }
                }
            } catch (Throwable ignored) {
                return false;
            } finally {
                if (br != null) {
                    try { br.close(); } catch (Throwable ignored) {}
                }
            }
            if (!hasAny) {
                return false;
            }
            boolean migrated = false;
            if (fileVersion < FORMAT_VERSION) {
                migrated = (rSamp > 0);
                synchronized (this) {
                    sr = profile.defaultSteerRatio;
                }
                rSamp = 0;
            }
            synchronized (this) {
                this.learnedSteerRatio = sr;
                this.ratioSamples = rSamp;
                this.learnedSasOffsetDeg = off;
                this.offsetSamples = oSamp;
                if (migrated) {
                    this.modSeq++;
                } else {
                    this.savedSeq = this.modSeq;
                }
            }
            return true;
        }
    }

    public boolean saveToFile(File f) {
        if (f == null) {
            return false;
        }
        synchronized (ioLock) {
            double sr;
            int rSamp;
            double off;
            int oSamp;
            int seqSnap;
            synchronized (this) {
                if (this.modSeq == this.savedSeq) {
                    return false;
                }
                sr = this.learnedSteerRatio;
                rSamp = this.ratioSamples;
                off = this.learnedSasOffsetDeg;
                oSamp = this.offsetSamples;
                seqSnap = this.modSeq;
            }
            File parent = f.getParentFile();
            if (parent != null && !parent.exists()) {
                parent.mkdirs();
            }
            File tmp = new File(parent, f.getName() + ".tmp");
            String body = String.format(Locale.US,
                    "v=%d\nsteer_ratio=%.4f\nratio_samples=%d\nsas_offset_deg=%.4f\noffset_samples=%d\n",
                    FORMAT_VERSION, sr, rSamp, off, oSamp);
            FileOutputStream fos = null;
            try {
                fos = new FileOutputStream(tmp, false);
                fos.write(body.getBytes("US-ASCII"));
                fos.flush();
                fos.close();
                fos = null;
                tmp.setReadable(true, false);
                if (f.exists() && !tmp.renameTo(f)) {
                    f.delete();
                }
                if (!f.exists() && !tmp.renameTo(f)) {
                    return false;
                }
                f.setReadable(true, false);
                synchronized (this) {
                    this.savedSeq = seqSnap;
                }
                return true;
            } catch (Throwable ignored) {
                if (tmp.exists()) {
                    tmp.delete();
                }
                return false;
            } finally {
                if (fos != null) {
                    try { fos.close(); } catch (Throwable ignored) {}
                }
            }
        }
    }

    private static double clamp(double v, double lo, double hi) {
        if (Double.isNaN(v)) return lo;
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }
}
