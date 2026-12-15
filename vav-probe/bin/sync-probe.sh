#!/system/bin/sh
# Sync vav-probe sessions and boot log from /data/hmgapi/public/vav_probe to <USB>/VAV_PROBE/.
# Strictly uses mksh built-ins and Android 4.4 toolbox commands only.

PUB="/data/hmgapi/public"
SRC_DIR="$PUB/vav_probe"
REC_SRC="$SRC_DIR/recordings"
HEARTBEAT="$SRC_DIR/sync_daemon.txt"
BOOT_LOG="$SRC_DIR/probe_boot.log"
ACTIVE_FLAG="$SRC_DIR/.camera_active"
SF_REQ="$SRC_DIR/.sf_req"
USB_SYNC_DONE="$SRC_DIR/.usb_sync_done"
USB_STATE_FILE="$SRC_DIR/.usb_state"

renice 19 $$ 2>/dev/null
renice -n 19 -p $$ 2>/dev/null
ionice $$ idle 2>/dev/null
ionice -c 3 -p $$ 2>/dev/null

mkdir -p "$PUB" "$SRC_DIR" "$REC_SRC"
chmod 755 "$PUB"
chmod 777 "$SRC_DIR" "$REC_SRC"

echo "started $(date)" > "$HEARTBEAT"
chmod 644 "$HEARTBEAT"

ACTIVE_TICKS=0
LAST_BOOT_SIG=""
LAST_CAL_SIG=""
LAST_USB_STATE=""

is_camera_active() {
    local apid
    if [ ! -f "$ACTIVE_FLAG" ]; then
        ACTIVE_TICKS=0
        return 1
    fi
    IFS= read -r apid < "$ACTIVE_FLAG" 2>/dev/null
    if [ -n "$apid" ] && [ -d "/proc/$apid" ]; then
        ACTIVE_TICKS=$((ACTIVE_TICKS + 1))
        if [ "$ACTIVE_TICKS" -lt 60 ]; then
            return 0
        fi
    fi
    rm "$ACTIVE_FLAG" 2>/dev/null
    ACTIVE_TICKS=0
    return 1
}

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
            case "$d" in
                */VAV_PROBE) candidate="$d" ;;
                *) candidate="$d/VAV_PROBE" ;;
            esac
            if is_writable_dir "$candidate"; then
                echo "$candidate"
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

set_usb_state() {
    local st="$1"
    if [ "$st" != "$LAST_USB_STATE" ]; then
        echo "$st" > "$USB_STATE_FILE.tmp" 2>/dev/null
        chmod 644 "$USB_STATE_FILE.tmp" 2>/dev/null
        mv "$USB_STATE_FILE.tmp" "$USB_STATE_FILE" 2>/dev/null
        LAST_USB_STATE="$st"
    fi
}

sync_recordings() {
    local rfile
    local rname
    local synced=""
    local made_dir=0
    [ -d "$REC_SRC" ] || return 0
    is_camera_active && return 0
    for rfile in "$REC_SRC"/*.mp4; do
        [ -f "$rfile" ] || continue
        if is_camera_active; then
            break
        fi
        if [ "$made_dir" -eq 0 ]; then
            mkdir -p "$USB_DST/recordings" 2>/dev/null
            chmod 755 "$USB_DST/recordings" 2>/dev/null
            made_dir=1
        fi
        rname="${rfile##*/}"
        if copy_atomic "$rfile" "$USB_DST/recordings/$rname"; then
            rm "$rfile" 2>/dev/null
            if [ -z "$synced" ]; then
                synced="$rname"
            else
                synced="$synced $rname"
            fi
        fi
    done
    if [ -n "$synced" ]; then
        sync
        echo "$synced" > "$USB_SYNC_DONE.tmp" 2>/dev/null
        chmod 644 "$USB_SYNC_DONE.tmp" 2>/dev/null
        mv "$USB_SYNC_DONE.tmp" "$USB_SYNC_DONE" 2>/dev/null
    fi
}

while true; do
    if [ -f "$SF_REQ" ]; then
        IFS= read -r sf_dir < "$SF_REQ" 2>/dev/null
        rm "$SF_REQ" 2>/dev/null
        if [ -n "$sf_dir" ] && [ -d "$sf_dir" ]; then
            dumpsys SurfaceFlinger > "$sf_dir/surfaceflinger.txt" 2>/dev/null
            chmod 644 "$sf_dir/surfaceflinger.txt" 2>/dev/null
        fi
    fi

    if is_camera_active; then
        sleep 2
        continue
    fi

    USB_DST=$(resolve_usb_dst)
    if [ -n "$USB_DST" ]; then
        set_usb_state "ready"
        sync_recordings

        DID_WRITE=0
        DID_SESSION=0
        for sdir in "$SRC_DIR"/session-*; do
            [ -d "$sdir" ] || continue
            if is_camera_active; then
                break
            fi
            if [ -f "$sdir/.done" ] && [ ! -f "$sdir/.synced" ]; then
                sname="${sdir##*/}"
                logcat -d -v time TCC_CAMERA_HAL:V TCC_V4l2_Camera:V TCC_CAMERA_MODULE:V TCC_RearCamera_HAL:V TCC_RearCamera_V4L2:V TCC_RearCamera_HAL_Module:V CameraService:V CameraClient:V RearCameraService:V RearCameraClient:V RearCamera-JNI:V gralloc:V BufferQueue:W GLSurfaceView:W Mali:W libEGL:W *:S > "$sdir/root_cam_logcat.txt" 2>/dev/null
                chmod 644 "$sdir/root_cam_logcat.txt" 2>/dev/null
                logcat -d -v time dalvikvm:D *:S | grep "GC_" > "$sdir/gc_logcat.txt" 2>/dev/null
                chmod 644 "$sdir/gc_logcat.txt" 2>/dev/null
                dmesg > "$sdir/dmesg.txt" 2>/dev/null
                chmod 644 "$sdir/dmesg.txt" 2>/dev/null
                copy_tree "$sdir" "$USB_DST/$sname"
                echo "ok $(date)" > "$sdir/.synced" 2>/dev/null
                DID_WRITE=1
                DID_SESSION=1
            fi
        done

        if [ "$DID_SESSION" -eq 1 ]; then
            sync_recordings
        fi

        if ! is_camera_active && [ -s "$BOOT_LOG" ]; then
            CUR_SIG=$(ls -l "$BOOT_LOG" 2>/dev/null)
            if [ "$CUR_SIG" != "$LAST_BOOT_SIG" ] || [ ! -f "$USB_DST/probe_boot.log" ]; then
                if copy_atomic "$BOOT_LOG" "$USB_DST/probe_boot.log"; then
                    LAST_BOOT_SIG="$CUR_SIG"
                    DID_WRITE=1
                fi
            fi
        fi

        if ! is_camera_active && [ -f "$USB_DST/cal_override.reset" ]; then
            rm "$SRC_DIR/cal_override.json" "$USB_DST/cal_override.reset" 2>/dev/null
            LAST_CAL_SIG=""
            DID_WRITE=1
        elif ! is_camera_active && [ -s "$USB_DST/cal_override.json" ]; then
            CUR_CAL_SIG=$(ls -l "$USB_DST/cal_override.json" 2>/dev/null)
            if [ "$CUR_CAL_SIG" != "$LAST_CAL_SIG" ] || [ ! -f "$SRC_DIR/cal_override.json" ]; then
                if copy_atomic "$USB_DST/cal_override.json" "$SRC_DIR/cal_override.json"; then
                    LAST_CAL_SIG="$CUR_CAL_SIG"
                    DID_WRITE=1
                fi
            fi
        fi

        if [ "$DID_WRITE" -eq 1 ]; then
            sync
        fi
    else
        set_usb_state "none"
        LAST_BOOT_SIG=""
        LAST_CAL_SIG=""
    fi
    sleep 2
done
