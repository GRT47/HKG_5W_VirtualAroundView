package dev.hkgvav.probe;

import android.net.LocalSocket;
import android.net.LocalSocketAddress;
import android.os.SystemClock;
import java.io.IOException;
import java.io.InputStream;

/**
 * Read-only client for the head unit's abstract socket "hscan_mux".
 * Can stay persistently connected across reverse sessions to detect R-gear entry timing
 * with zero allocations and dynamically dispatch records to an active session's listener.
 */
public final class HscanTelemetry implements Runnable {
    public static final String SOCKET = "hscan_mux";

    public interface RawTap {
        void onChunk(byte[] buf, int off, int len, long tMs);
    }

    public interface GearTransitionListener {
        void onGearChanged(int prevGear, int newGear, long uptimeMs);
    }

    private final HscanFramer framer;
    private final Object lock = new Object();
    private volatile HscanFramer.RecordListener activeListener;
    private volatile HscanFramer.RecordListener backgroundListener;
    private volatile HscanFramer.RecordListener learnListener;
    private volatile GearTransitionListener gearListener;
    private volatile RawTap rawTap;
    private volatile boolean stop;
    private volatile boolean connected;
    private volatile long connects;
    private volatile long bytesRead;
    private volatile long lastDataMs;
    private volatile String lastError = "";
    private static final int GEAR_R_DEBOUNCE_SAMPLES = 2;
    private volatile int lastWatcherGear = -1;
    private int watcherGearRStreak;
    private boolean watcherGearRConfirmed;
    private volatile VehicleProfile vehicleProfile = VehicleProfile.NIRO_EV;
    private Thread thread;

    public HscanTelemetry() {
        this((HscanFramer.RecordListener) null);
    }

    public HscanTelemetry(HscanFramer.RecordListener initialListener) {
        this.activeListener = initialListener;
        this.framer = new HscanFramer(new HscanFramer.RecordListener() {
            @Override
            public void onRecord(int fn, byte[] buf, int off, int len, long tMs) {
                int gear = vehicleProfile.decodeGear(fn & 0xFF, buf, off, len);
                if (gear >= 0) {
                    int prev = lastWatcherGear;
                    if (gear == 7) {
                        watcherGearRStreak++;
                        lastWatcherGear = gear;
                        if (!watcherGearRConfirmed && watcherGearRStreak >= GEAR_R_DEBOUNCE_SAMPLES) {
                            watcherGearRConfirmed = true;
                            GearTransitionListener gl = gearListener;
                            if (gl != null) {
                                gl.onGearChanged(prev == 7 ? -1 : prev, 7, tMs);
                            }
                        }
                    } else {
                        watcherGearRStreak = 0;
                        if (gear != prev || watcherGearRConfirmed) {
                            boolean wasR = watcherGearRConfirmed;
                            watcherGearRConfirmed = false;
                            lastWatcherGear = gear;
                            GearTransitionListener gl = gearListener;
                            if (gl != null) {
                                gl.onGearChanged(wasR ? 7 : prev, gear, tMs);
                            }
                        }
                    }
                }
                HscanFramer.RecordListener bg = backgroundListener;
                if (bg != null) {
                    bg.onRecord(fn, buf, off, len, tMs);
                }
                HscanFramer.RecordListener lr = learnListener;
                if (lr != null) {
                    lr.onRecord(fn, buf, off, len, tMs);
                }
                HscanFramer.RecordListener l = activeListener;
                if (l != null) {
                    l.onRecord(fn, buf, off, len, tMs);
                }
            }
        });
    }

    public void setRecordListener(HscanFramer.RecordListener listener) {
        this.activeListener = listener;
    }

    public void setBackgroundListener(HscanFramer.RecordListener listener) {
        this.backgroundListener = listener;
    }

    public void setLearnListener(HscanFramer.RecordListener listener) {
        this.learnListener = listener;
    }

    public void setGearTransitionListener(GearTransitionListener listener) {
        this.gearListener = listener;
    }

    public void setRawTap(RawTap tap) {
        this.rawTap = tap;
    }

    public void setVehicleProfile(VehicleProfile p) {
        if (p != null) {
            this.vehicleProfile = p;
        }
    }

    public VehicleProfile vehicleProfile() {
        return vehicleProfile;
    }

    public synchronized void start() {
        if (thread != null) return;
        stop = false;
        thread = new Thread(this, "vav-hscan");
        thread.setDaemon(true);
        thread.start();
    }

    public synchronized void stop() {
        stop = true;
        rawTap = null;
        if (thread != null) {
            thread.interrupt();
            thread = null;
        }
    }

    public boolean isConnected() {
        return connected;
    }

    public int currentGear() {
        return lastWatcherGear;
    }

    public long connects() {
        return connects;
    }

    public long bytesRead() {
        return bytesRead;
    }

    public String lastError() {
        return lastError;
    }

    public HscanFramer framer() {
        return framer;
    }

    @Override
    public void run() {
        byte[] buf = new byte[4096];
        long backoffMs = 500;
        while (!stop) {
            LocalSocket sock = new LocalSocket();
            try {
                sock.connect(new LocalSocketAddress(SOCKET, LocalSocketAddress.Namespace.ABSTRACT));
                sock.setSoTimeout(3000);
                connected = true;
                connects++;
                backoffMs = 500;
                lastDataMs = SystemClock.uptimeMillis();
                lastWatcherGear = -1;
                watcherGearRStreak = 0;
                watcherGearRConfirmed = false;
                synchronized (lock) {
                    framer.reset();
                }
                InputStream in = sock.getInputStream();
                while (!stop) {
                    int n;
                    try {
                        n = in.read(buf);
                    } catch (IOException timeout) {
                        if (SystemClock.uptimeMillis() - lastDataMs > 10000) {
                            throw timeout;
                        }
                        continue;
                    }
                    if (n < 0) {
                        throw new IOException("hscan_mux EOF");
                    }
                    long t = SystemClock.uptimeMillis();
                    bytesRead += n;
                    lastDataMs = t;
                    RawTap tap = rawTap;
                    if (tap != null) {
                        tap.onChunk(buf, 0, n, t);
                    }
                    synchronized (lock) {
                        framer.feed(buf, 0, n, t);
                    }
                }
            } catch (Throwable e) {
                lastError = String.valueOf(e.getMessage());
            } finally {
                connected = false;
                try {
                    sock.close();
                } catch (IOException ignored) {
                }
            }
            if (stop) break;
            SystemClock.sleep(backoffMs);
            backoffMs = Math.min(backoffMs * 2, 5000);
        }
    }
}
