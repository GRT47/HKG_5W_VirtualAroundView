package dev.hkgvav.probe;

import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Pure-Java asynchronous boot/diagnostic logger and monotonic session ID generator.
 * Never blocks hook or camera threads with synchronous file I/O and installs an
 * UncaughtExceptionHandler to flush buffered entries before process exit.
 */
public final class BootLogger {
    public static final String DEFAULT_ROOT_DIR = "/data/hmgapi/public/vav_probe";
    private static final long MAX_BYTES = 256L * 1024L;
    private static final int QUEUE_CAP = 512;
    private static final AtomicInteger SESSION_SEQ = new AtomicInteger(0);

    private static volatile File targetFile = new File(DEFAULT_ROOT_DIR, "probe_boot.log");
    private static volatile boolean fileLoggingEnabled = false;
    private static volatile boolean crashHandlerInstalled = false;

    private static final BlockingQueue<Object> QUEUE = new LinkedBlockingQueue<Object>(QUEUE_CAP);
    private static volatile Thread workerThread;
    private static volatile boolean stopWorker = false;
    private static final Object START_LOCK = new Object();

    private BootLogger() {
    }

    /**
     * Generates a unique session directory name with millisecond precision and monotonic sequence
     * suffix so back-to-back sessions within the same second never collide (C5).
     */
    public static String nextSessionDirName(long epochMs) {
        int seq = SESSION_SEQ.incrementAndGet() % 1000;
        if (seq < 0) seq = -seq;
        SimpleDateFormat fmt = new SimpleDateFormat("yyyyMMdd-HHmmss-SSS", Locale.US);
        return "session-" + fmt.format(new Date(epochMs)) + String.format(Locale.US, "-%03d", seq);
    }

    public static void setLogFile(File file) {
        if (file != null) {
            targetFile = file;
        }
    }

    public static void setFileLoggingEnabled(boolean enabled) {
        fileLoggingEnabled = enabled;
    }

    public static boolean isFileLoggingEnabled() {
        return fileLoggingEnabled;
    }

    public static void log(String msg) {
        if (!fileLoggingEnabled || msg == null) return;
        enqueueLine(msg);
    }

    public static void logAlways(String msg) {
        if (msg == null) return;
        enqueueLine(msg);
    }

    private static void enqueueLine(String msg) {
        ensureWorkerStarted();
        String stamp = new SimpleDateFormat("MM-dd HH:mm:ss.SSS", Locale.US).format(new Date());
        QUEUE.offer(stamp + " " + msg + "\n");
    }

    public static void flush(long timeoutMs) {
        Thread wt = workerThread;
        if (wt == null || !wt.isAlive()) {
            return;
        }
        CountDownLatch latch = new CountDownLatch(1);
        if (!QUEUE.offer(latch)) {
            return;
        }
        try {
            latch.await(Math.max(50L, timeoutMs), TimeUnit.MILLISECONDS);
        } catch (InterruptedException ignored) {
        }
    }

    public static void installCrashFlushHandler() {
        if (crashHandlerInstalled) return;
        synchronized (START_LOCK) {
            if (crashHandlerInstalled) return;
            crashHandlerInstalled = true;
            final Thread.UncaughtExceptionHandler prev = Thread.getDefaultUncaughtExceptionHandler();
            Thread.setDefaultUncaughtExceptionHandler(new Thread.UncaughtExceptionHandler() {
                @Override
                public void uncaughtException(Thread t, Throwable e) {
                    try {
                        String tName = (t == null) ? "null" : t.getName();
                        logAlways("FATAL uncaught in " + tName + ": " + e);
                        flush(500L);
                    } catch (Throwable ignored) {
                    }
                    if (prev != null) {
                        prev.uncaughtException(t, e);
                    }
                }
            });
        }
    }

    /**
     * Test helper to reset queue/worker state cleanly between isolated host unit tests.
     */
    static void resetForTests(File newTarget, boolean enabled) {
        flush(500L);
        stopWorker = true;
        Thread wt = workerThread;
        if (wt != null) {
            wt.interrupt();
            try { wt.join(500L); } catch (InterruptedException ignored) {}
            workerThread = null;
        }
        QUEUE.clear();
        stopWorker = false;
        targetFile = newTarget != null ? newTarget : new File(DEFAULT_ROOT_DIR, "probe_boot.log");
        fileLoggingEnabled = enabled;
    }

    private static void ensureWorkerStarted() {
        Thread wt = workerThread;
        if (wt != null && wt.isAlive()) return;
        synchronized (START_LOCK) {
            if (workerThread != null && workerThread.isAlive()) return;
            stopWorker = false;
            Thread t = new Thread(new Runnable() {
                @Override
                public void run() {
                    writerLoop();
                }
            }, "vav-boot-log");
            t.setDaemon(true);
            t.start();
            workerThread = t;
        }
    }

    private static void writerLoop() {
        StringBuilder batch = new StringBuilder(1024);
        while (!stopWorker) {
            try {
                Object first = QUEUE.take();
                batch.setLength(0);
                CountDownLatch latch = null;
                if (first instanceof String) {
                    batch.append((String) first);
                } else if (first instanceof CountDownLatch) {
                    latch = (CountDownLatch) first;
                }

                Object next;
                while (latch == null && (next = QUEUE.poll()) != null) {
                    if (next instanceof String) {
                        batch.append((String) next);
                        if (batch.length() >= 8192) {
                            break;
                        }
                    } else if (next instanceof CountDownLatch) {
                        latch = (CountDownLatch) next;
                        break;
                    }
                }

                if (batch.length() > 0) {
                    writeBatch(batch.toString());
                }
                if (latch != null) {
                    latch.countDown();
                }
            } catch (InterruptedException ie) {
                if (stopWorker) break;
            } catch (Throwable ignored) {
            }
        }
    }

    private static void writeBatch(String text) {
        try {
            File f = targetFile;
            if (f == null) return;
            File dir = f.getParentFile();
            if (dir != null && !dir.exists()) {
                dir.mkdirs();
            }
            if (f.exists() && f.length() > MAX_BYTES) {
                f.delete();
            }
            OutputStreamWriter osw = new OutputStreamWriter(new FileOutputStream(f, true), "UTF-8");
            try {
                osw.write(text);
                osw.flush();
            } finally {
                osw.close();
            }
            f.setReadable(true, false);
        } catch (Throwable ignored) {
        }
    }
}
