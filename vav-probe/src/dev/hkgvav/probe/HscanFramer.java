package dev.hkgvav.probe;

/**
 * Re-frames the hscan_mux byte stream into 264-byte MICOM CAN-record packets
 * and dispatches each [fn][len][data...] record to a RecordListener.
 */
public final class HscanFramer {
    public static final int PACKET = 264;
    public static final int MAX_RECORDS = 84;
    static final int REC_START = 11;
    static final int REC_END = 263;

    public interface RecordListener {
        void onRecord(int fn, byte[] buf, int off, int len, long tMs);
    }

    private final RecordListener listener;
    private final byte[] buf = new byte[PACKET * 8];
    private int start;
    private int end;

    private long packets;
    private long badPackets;
    private long records;
    private long badRecords;
    private long resyncs;
    private long ignored;
    private long listenerErrors;
    private long garbageBytes;
    private boolean inGarbage;

    public HscanFramer(RecordListener listener) {
        this.listener = listener;
    }

    public long packets() {
        return packets;
    }

    public long badPackets() {
        return badPackets;
    }

    public long records() {
        return records;
    }

    public long badRecords() {
        return badRecords;
    }

    public long resyncs() {
        return resyncs;
    }

    public long ignoredPackets() {
        return ignored;
    }

    public long listenerErrors() {
        return listenerErrors;
    }

    public long garbageBytes() {
        return garbageBytes;
    }

    public void reset() {
        start = 0;
        end = 0;
        inGarbage = false;
    }

    public void feed(byte[] b, int off, int len, long tMs) {
        if (b == null || off < 0 || len <= 0 || off > b.length || len > b.length - off) {
            return;
        }
        try {
            while (len > 0) {
                if (start > 0 && end + len > buf.length) {
                    System.arraycopy(buf, start, buf, 0, end - start);
                    end -= start;
                    start = 0;
                }
                int n = Math.min(len, buf.length - end);
                System.arraycopy(b, off, buf, end, n);
                end += n;
                off += n;
                len -= n;
                process(tMs);
            }
        } catch (RuntimeException e) {
            listenerErrors++;
            reset();
        }
    }

    private void process(long tMs) {
        while (end - start >= 4) {
            int hdr = findHeader();
            if (hdr < 0) {
                int keep = Math.min(3, end - start);
                int drop = (end - start) - keep;
                if (drop > 0) {
                    if (!inGarbage) {
                        resyncs++;
                        inGarbage = true;
                    }
                    garbageBytes += drop;
                    start += drop;
                }
                return;
            }
            if (hdr > start) {
                if (!inGarbage) {
                    resyncs++;
                    inGarbage = true;
                }
                garbageBytes += (hdr - start);
                start = hdr;
            }
            if (end - start < PACKET) {
                return;
            }
            inGarbage = false;

            int bodyLen = ((buf[start + 6] & 0xFF) << 8) | (buf[start + 7] & 0xFF);
            if (bodyLen != 0x100 || !xorValid(start)) {
                badPackets++;
                start += 1;
                continue;
            }

            int fnHi = buf[start + 4] & 0xFF;
            int fnLo = buf[start + 5] & 0xFF;
            int echo = buf[start + 8] & 0xFF;
            if (fnHi != 0x8B || fnLo != 0xC7 || echo != 0xC7) {
                ignored++;
                start += PACKET;
                continue;
            }

            int count = (buf[start + 9] & 0xFF) | ((buf[start + 10] & 0xFF) << 8);
            if (!validateRecords(start, count)) {
                badPackets++;
                badRecords += count;
                start += PACKET;
                continue;
            }

            packets++;
            int pos = start + REC_START;
            for (int i = 0; i < count; i++) {
                int fn = buf[pos] & 0xFF;
                int rlen = buf[pos + 1] & 0xFF;
                pos += 2;
                records++;
                if (listener != null) {
                    try {
                        listener.onRecord(fn, buf, pos, rlen, tMs);
                    } catch (RuntimeException e) {
                        listenerErrors++;
                    }
                }
                pos += rlen;
            }
            start += PACKET;
        }
    }

    private int findHeader() {
        for (int i = start; i <= end - 4; i++) {
            if ((buf[i] & 0xFF) == 0xFF
                    && (buf[i + 1] & 0xFF) == 0x0B
                    && (buf[i + 2] & 0xFF) == 0x8E
                    && (buf[i + 3] & 0xFF) == 0x01) {
                return i;
            }
        }
        return -1;
    }

    private boolean xorValid(int offset) {
        int x = 0;
        for (int i = 0; i < PACKET; i++) {
            x ^= (buf[offset + i] & 0xFF);
        }
        return x == 0;
    }

    private boolean validateRecords(int offset, int count) {
        if (count < 0 || count > MAX_RECORDS) {
            return false;
        }
        int pos = offset + REC_START;
        int limit = offset + REC_END;
        for (int i = 0; i < count; i++) {
            if (pos + 2 > limit) {
                return false;
            }
            int rlen = buf[pos + 1] & 0xFF;
            if (rlen < 1 || rlen > 8 || pos + 2 + rlen > limit) {
                return false;
            }
            pos += 2 + rlen;
        }
        for (int i = pos; i < limit; i++) {
            if (buf[i] != 0) {
                return false;
            }
        }
        return true;
    }
}
