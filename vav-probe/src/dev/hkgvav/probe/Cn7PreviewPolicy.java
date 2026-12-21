package dev.hkgvav.probe;

/** A missed OEM stop must not leave VAV behind. Never exit from speed alone. */
final class Cn7PreviewPolicy {
    private long driveMs = -1, wheelMs = -1;
    private boolean sawStockOn;
    private int fastSamples;

    synchronized void gear(int gear, int stock, long now) {
        if (stock == 1) sawStockOn = true;
        if (gear != VehicleProfile.DEFAULT_GEAR_D || !fresh(driveMs, now)) fastSamples = 0;
        driveMs = gear == VehicleProfile.DEFAULT_GEAR_D ? now : -1;
    }

    synchronized boolean wheels(CanSignals.Snapshot s, long now) {
        if (!fresh(wheelMs, now)) fastSamples = 0;
        if (now == wheelMs) return false;
        wheelMs = now;
        if (s.gear != VehicleProfile.DEFAULT_GEAR_D || !fresh(driveMs, now) || !OdometryTracker.isWheelSamplePlausible(s)
                || !(Math.min(Math.min(s.whlFl, s.whlFr), Math.min(s.whlRl, s.whlRr)) >= 7.0)
                || (s.whlFl + s.whlFr + s.whlRl + s.whlRr) * 0.25 < 10.0) {
            fastSamples = 0;
            return false;
        }
        fastSamples++;
        return sawStockOn && fastSamples % 5 == 2;
    }

    synchronized boolean canExit(int gear, int stock, long now) {
        return sawStockOn && stock == 0 && gear == VehicleProfile.DEFAULT_GEAR_D && fastSamples >= 2
                && fresh(driveMs, now) && fresh(wheelMs, now);
    }

    private static boolean fresh(long stamp, long now) {
        return stamp >= 0 && now >= stamp && now - stamp <= 250L;
    }
}
