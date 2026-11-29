#!/system/bin/sh
# Sync vav-probe sessions and boot log from /data/hmgapi/public/vav_probe to <USB>/VAV_PROBE/.
# Strictly uses mksh built-ins and Android 4.4 toolbox commands only.

PUB="/data/hmgapi/public"
SRC_DIR="$PUB/vav_probe"
HEARTBEAT="$SRC_DIR/sync_daemon.txt"
BOOT_LOG="$SRC_DIR/probe_boot.log"

mkdir -p "$PUB" "$SRC_DIR"
chmod 755 "$PUB"
chmod 777 "$SRC_DIR"

echo "started $(date)" > "$HEARTBEAT"
chmod 644 "$HEARTBEAT"

copy_atomic() {
    local src="$1"
    local dst="$2"
    [ -s "$src" ] || return 0
    cp "$src" "$dst.tmp" 2>/dev/null || return 1
    chmod 644 "$dst.tmp" 2>/dev/null
    mv "$dst.tmp" "$dst" 2>/dev/null || {
        rm "$dst.tmp" 2>/dev/null
        return 1
    }
    return 0
}

copy_tree() {
    local src="$1"
    local dst="$2"
    local item
    local name
    [ -d "$src" ] || return 0
    mkdir -p "$dst"
    chmod 755 "$dst"
    for item in "$src"/*; do
        [ -e "$item" ] || continue
        name="${item##*/}"
        if [ -d "$item" ]; then
            copy_tree "$item" "$dst/$name"
        elif [ -f "$item" ]; then
            cp "$item" "$dst/$name"
            chmod 644 "$dst/$name"
        fi
    done
}

is_writable_dir() {
    local d="$1"
    local probe="$d/.vav_write_test"
    mkdir -p "$d" 2>/dev/null || return 1
    echo "ok" > "$probe" 2>/dev/null || return 1
    rm "$probe" 2>/dev/null
    return 0
}

resolve_usb_dst() {
    local udirs
    local d
    local candidate
    udirs=$(hmgapid usb 2>/dev/null)
    if [ -n "$udirs" ]; then
        for d in $udirs; do
            [ -d "$d" ] || continue
            if is_writable_dir "$d"; then
                echo "$d"
                return 0
            fi
        done
    fi
    for candidate in /mnt/media_rw/usb0 /storage/usb0 /mnt/media_rw/usb1 /storage/usb1; do
        if [ -d "$candidate" ] && is_writable_dir "$candidate/VAV_PROBE"; then
            echo "$candidate/VAV_PROBE"
            return 0
        fi
    done
    return 1
}

while true; do
    chmod 777 "$SRC_DIR" 2>/dev/null
    echo "tick $(date)" > "$HEARTBEAT" 2>/dev/null

    USB_DST=$(resolve_usb_dst)
    if [ -n "$USB_DST" ]; then
        copy_atomic "$BOOT_LOG" "$USB_DST/probe_boot.log"
        copy_atomic "$HEARTBEAT" "$USB_DST/sync_daemon.txt"
        for sdir in "$SRC_DIR"/session-*; do
            [ -d "$sdir" ] || continue
            if [ -f "$sdir/.done" ] && [ ! -f "$sdir/.synced" ]; then
                sname="${sdir##*/}"
                logcat -d -v time TCC_CAMERA_HAL:V TCC_V4l2_Camera:V TCC_CAMERA_MODULE:V TCC_RearCamera_HAL:V TCC_RearCamera_V4L2:V TCC_RearCamera_HAL_Module:V CameraService:V CameraClient:V RearCameraService:V RearCameraClient:V RearCamera-JNI:V gralloc:V BufferQueue:W GLSurfaceView:W Mali:W libEGL:W *:S > "$sdir/root_cam_logcat.txt" 2>/dev/null
                chmod 644 "$sdir/root_cam_logcat.txt" 2>/dev/null
                dmesg > "$sdir/dmesg.txt" 2>/dev/null
                chmod 644 "$sdir/dmesg.txt" 2>/dev/null
                copy_tree "$sdir" "$USB_DST/$sname"
                sync
                echo "ok $(date)" > "$sdir/.synced" 2>/dev/null
            fi
        done
        sync
    fi
    sleep 5
done
