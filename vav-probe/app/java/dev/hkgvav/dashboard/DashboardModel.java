package dev.hkgvav.dashboard;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Pure-Java settings schema, control metadata, and auto-calibration parser
 * for the Virtual Around View in-car dashboard (must stay free of android.* and org.json.*
 * so HostTests validates 1:1 parity with vav-probe/settings.json on the host JVM).
 */
public final class DashboardModel {
    public static final int CAT_TUNING = 0;
    public static final int CAT_DISPLAY = 1;
    public static final int CAT_DIAGNOSTIC = 2;

    public static final int KIND_TOGGLE = 0;
    public static final int KIND_STEPPER = 1;
    public static final int KIND_SEGMENTED = 2;

    public static final String[] CATEGORY_TITLES = new String[] {
            "핵심 · 보정",
            "화면 · 녹화",
            "진단 · 고급"
    };

    public static final class Option {
        public final String value;
        public final String shortLabel;
        public final String longLabel;

        public Option(String value, String shortLabel, String longLabel) {
            this.value = value;
            this.shortLabel = shortLabel;
            this.longLabel = longLabel;
        }
    }

    public static final class SettingSpec {
        public final String key;
        public final int category;
        public final int kind;
        public final String title;
        public final String subtitle;
        public final boolean defaultBool;
        public final String defaultStr;
        public final Option[] options;

        public SettingSpec(String key, int category, int kind, String title, String subtitle,
                           boolean defaultBool, String defaultStr, Option[] options) {
            this.key = key;
            this.category = category;
            this.kind = kind;
            this.title = title;
            this.subtitle = subtitle;
            this.defaultBool = defaultBool;
            this.defaultStr = defaultStr;
            this.options = options;
        }
    }

    public static final List<SettingSpec> ALL_SPECS = buildSpecs();

    private DashboardModel() {
    }

    private static SettingSpec toggle(String key, int cat, String title, String sub, boolean def) {
        return new SettingSpec(key, cat, KIND_TOGGLE, title, sub, def, null, null);
    }

    private static SettingSpec stepper(String key, int cat, String title, String sub, String def, Option... opts) {
        return new SettingSpec(key, cat, KIND_STEPPER, title, sub, false, def, opts);
    }

    private static SettingSpec segmented(String key, int cat, String title, String sub, String def, Option... opts) {
        return new SettingSpec(key, cat, KIND_SEGMENTED, title, sub, false, def, opts);
    }

    private static Option opt(String val, String shortLbl, String longLbl) {
        return new Option(val, shortLbl, longLbl);
    }

    private static List<SettingSpec> buildSpecs() {
        List<SettingSpec> list = new ArrayList<SettingSpec>(27);

        // Category 0: 핵심 · 보정 (13)
        list.add(segmented("can_profile_mode", CAT_TUNING,
                "차량 CAN 자동 감지",
                "차종별 HSCAN 맵 자동 감지 또는 고정 · 학습값 선택",
                "auto",
                opt("auto", "자동", "자동 감지 (권장 — DE22EV/IKPE2/CN7/학습값)"),
                opt("de22ev", "DE22EV", "고정 DE22EV (0x29/0x46/0x21)"),
                opt("ikpe2", "IKPE2", "고정 IKPE2/CN7 (0x6E/0x53/0x5E)"),
                opt("learned", "학습값", "학습된 프로파일 사용")));

        list.add(toggle("can_learn_mode", CAT_TUNING,
                "CAN 학습 모드 (신규 차종)",
                "ON 시 정차 변속(P→R→N→D) · 핸들 좌우 · 저속 전후진으로 자동 탐색",
                false));

        list.add(toggle("can_profile_reset", CAT_TUNING,
                "저장된 CAN 프로파일 초기화",
                "ON 후 확인 시 저장된 학습/감지값(auto_can_profile.json) 삭제 후 재감지",
                false));

        list.add(stepper("steer_ratio", CAT_TUNING,
                "조향비 보정 (Steer Ratio)",
                "auto: 저속 주차 자동 학습 (기본 13.3)",
                "auto",
                opt("auto", "AUTO", "자동 학습 (기준 13.3)"),
                opt("12.5", "12.5", "12.5 (예민함)"),
                opt("13.0", "13.0", "13.0"),
                opt("13.3", "13.3", "13.3 (니로 EV 순정)"),
                opt("13.8", "13.8", "13.8"),
                opt("14.5", "14.5", "14.5 (구형)")));

        list.add(stepper("yaw_offset_deg", CAT_TUNING,
                "카메라 요 트림 (Yaw Trim)",
                "좌우 회전 미세 각도 보정 (-3.0° ~ +3.0°, 권장 -2.0°)",
                "-2.0",
                opt("-3.0", "-3.0°", "-3.0 deg"),
                opt("-2.5", "-2.5°", "-2.5 deg"),
                opt("-2.0", "-2.0°", "-2.0 deg (권장)"),
                opt("-1.5", "-1.5°", "-1.5 deg"),
                opt("-1.0", "-1.0°", "-1.0 deg"),
                opt("-0.5", "-0.5°", "-0.5 deg"),
                opt("0.0", "0.0°", "0.0 deg"),
                opt("+0.5", "+0.5°", "+0.5 deg"),
                opt("+1.0", "+1.0°", "+1.0 deg"),
                opt("+2.0", "+2.0°", "+2.0 deg"),
                opt("+3.0", "+3.0°", "+3.0 deg")));

        list.add(stepper("pitch_offset_deg", CAT_TUNING,
                "카메라 피치 트림 (Pitch Trim)",
                "상하 기울기·사다리꼴 왜곡 보정 (-2.0° ~ +3.0°, 권장 +2.0°)",
                "+2.0",
                opt("-2.0", "-2.0°", "-2.0 deg"),
                opt("-1.5", "-1.5°", "-1.5 deg"),
                opt("-1.0", "-1.0°", "-1.0 deg"),
                opt("-0.5", "-0.5°", "-0.5 deg"),
                opt("0.0", "0.0°", "0.0 deg"),
                opt("+0.5", "+0.5°", "+0.5 deg"),
                opt("+1.0", "+1.0°", "+1.0 deg"),
                opt("+1.5", "+1.5°", "+1.5 deg"),
                opt("+2.0", "+2.0°", "+2.0 deg (권장)"),
                opt("+2.5", "+2.5°", "+2.5 deg"),
                opt("+3.0", "+3.0°", "+3.0 deg")));

        list.add(segmented("wheel_diff_weight", CAT_TUNING,
                "후륜 휠속도 차 융합 비중",
                "선회 시 조향각 + 후륜 휠속도 상보 융합",
                "45",
                opt("0", "0%", "0% (조향각 단독)"),
                opt("25", "25%", "25%"),
                opt("45", "45%", "45% (권장)"),
                opt("70", "70%", "70%")));

        list.add(stepper("camera_latency_ms", CAT_TUNING,
                "카메라-CAN 지연 보정",
                "영상 프레임과 CAN 타임스탬프 정렬",
                "60",
                opt("0", "0 ms", "0 ms"),
                opt("30", "30 ms", "30 ms"),
                opt("60", "60 ms", "60 ms (기본)"),
                opt("120", "120 ms", "120 ms"),
                opt("200", "200 ms", "200 ms"),
                opt("350", "350 ms", "350 ms")));

        list.add(toggle("sas_zero_cal", CAT_TUNING,
                "직진 조향 영점 자동 학습",
                "D단 직진 주행(6~90km/h) 중 핸들 영점 자동 보정",
                true));

        list.add(toggle("cold_boot_prewarm", CAT_TUNING,
                "조기 핸드오버 & Camera(0) 사전 워밍",
                "부팅 완료 직후 CameraService 조기 기동 · HAL 예열로 준비 단축",
                true));

        list.add(toggle("show_ready_notice", CAT_TUNING,
                "부팅 준비 완료 알림 (3초)",
                "부팅 후 핸드오버·예열 완료 시 3초간 준비 완료 배너 표시",
                true));

        list.add(toggle("live_rear_wedge", CAT_TUNING,
                "범퍼 직후방 라이브 웨지 합성",
                "범퍼 바로 뒤 움직이는 바닥 스트립 실시간 합성",
                true));

        list.add(toggle("show_hud_badge", CAT_TUNING,
                "상태 HUD 배지 표시",
                "좌측 상단 FPS · 기어 · 속도 · SR 계측 배지",
                true));

        // Category 1: 화면 · 녹화 (7)
        list.add(segmented("layout_mode", CAT_DISPLAY,
                "분할화면 레이아웃",
                "좌측 순정 버튼(140px) 유지 여부 선택",
                "split_1140_640",
                opt("split_1140_640", "1140+640", "순정 버튼 유지 (1140x720 + 640x720)"),
                opt("fullscreen_split", "1280+640", "전체화면 (1280x720 + 640x720)")));

        list.add(toggle("record_video", CAT_DISPLAY,
                "후진 USB 영상 녹화 (.mp4)",
                "R단 진입 시 좌측+어라운드뷰를 USB/VAV_PROBE에 녹화",
                false));

        list.add(segmented("overlay_layer", CAT_DISPLAY,
                "오버레이 윈도우 레이어",
                "순정 분할화면 가드 vs 상위 레이어 강제",
                "rear_camera",
                opt("rear_camera", "순정+가드", "표준 후방카메라 레이어 (권장)"),
                opt("above_split", "강제 상위", "분할화면 상위 강제 (2045/2046)")));

        list.add(segmented("preview_size", CAT_DISPLAY,
                "카메라 입력 해상도",
                "자동: tcc897x 720x480 / tcc803x 1280x720",
                "default",
                opt("default", "자동", "자동 (tcc897x 720x480 / tcc803x 1280x720)"),
                opt("720x480", "720x480", "720x480 (NTSC)"),
                opt("640x480", "640x480", "640x480 (VGA)"),
                opt("1280x720", "1280x720", "1280x720 (HD)")));

        list.add(stepper("capture_mode", CAT_DISPLAY,
                "동작 모드 (Operating Mode)",
                "일반 사용 시 실시간 GPU 어라운드뷰 권장",
                "vav_live_gl",
                opt("vav_live_gl", "어라운드뷰", "실시간 GPU 분할 어라운드뷰 (권장)"),
                opt("camera_api_replace", "진단 CAM0", "진단 녹화기 Camera(0)"),
                opt("rearcam_id1_gl", "진단 ID1", "진단 녹화기 RearCamera(1) GL"),
                opt("telemetry_only", "순정+CAN", "순정 화면 + CAN 계측만")));

        list.add(toggle("auto_fallback", CAT_DISPLAY,
                "무응답 시 순정 화면 자동 복귀",
                "3.0초 내 영상 프레임 없으면 순정 카메라로 안전 복귀",
                true));

        list.add(toggle("enable_hscan", CAT_DISPLAY,
                "HSCAN 실시간 오도메트리 수신",
                "hscan_mux 차속·조향각·기어 실시간 수신 (필수)",
                true));

        // Category 2: 진단 · 고급 (7)
        list.add(toggle("debug_logging", CAT_DIAGNOSTIC,
                "USB 상세 진단 로그 저장",
                "세션 CSV · report · dmesg · logcat을 USB에 동기화",
                false));

        list.add(segmented("preview_format", CAT_DIAGNOSTIC,
                "카메라 픽셀 포맷",
                "Gen5W 정상 출력은 YUY2만 지원 (NV21/YV12 진단용)",
                "default",
                opt("default", "자동YUY2", "YUY2 자동+재시도 (권장)"),
                opt("yuy2", "YUY2", "YUY2 고정"),
                opt("nv21", "NV21", "NV21 (진단 전용)"),
                opt("yv12", "YV12", "YV12 (진단 전용)")));

        list.add(toggle("force_fallback_test", CAT_DIAGNOSTIC,
                "강제 폴백 테스트 (1.0초 후)",
                "후진 1.0초 후 순정 카메라 복귀 동작 테스트용",
                false));

        list.add(segmented("target_fps", CAT_DIAGNOSTIC,
                "진단 프레임 덤프 FPS",
                "진단 녹화기 모드 전용",
                "10",
                opt("5", "5 FPS", "5 FPS"),
                opt("10", "10 FPS", "10 FPS"),
                opt("15", "15 FPS", "15 FPS")));

        list.add(segmented("max_duration_sec", CAT_DIAGNOSTIC,
                "진단 녹화 최대 시간",
                "진단 녹화기 모드 전용",
                "90",
                opt("30", "30초", "30 sec"),
                opt("60", "60초", "60 sec"),
                opt("90", "90초", "90 sec"),
                opt("120", "120초", "120 sec")));

        list.add(segmented("max_session_mb", CAT_DIAGNOSTIC,
                "진단 세션 최대 용량",
                "진단 녹화기 모드 전용",
                "40",
                opt("20", "20 MB", "20 MB"),
                opt("40", "40 MB", "40 MB"),
                opt("80", "80 MB", "80 MB")));

        list.add(toggle("dump_raw_frames", CAT_DIAGNOSTIC,
                "초기 무손실 RAW 프레임 3장 저장",
                "진단 녹화기 모드 전용",
                true));

        return Collections.unmodifiableList(list);
    }

    public static Map<String, Object> defaultsMap() {
        Map<String, Object> m = new LinkedHashMap<String, Object>(ALL_SPECS.size());
        for (int i = 0; i < ALL_SPECS.size(); i++) {
            SettingSpec sp = ALL_SPECS.get(i);
            m.put(sp.key, sp.kind == KIND_TOGGLE ? Boolean.valueOf(sp.defaultBool) : sp.defaultStr);
        }
        return m;
    }

    public static List<SettingSpec> itemsForCategory(int cat) {
        List<SettingSpec> out = new ArrayList<SettingSpec>();
        for (int i = 0; i < ALL_SPECS.size(); i++) {
            SettingSpec sp = ALL_SPECS.get(i);
            if (sp.category == cat) {
                out.add(sp);
            }
        }
        return out;
    }

    public static SettingSpec findByKey(String key) {
        if (key == null) return null;
        for (int i = 0; i < ALL_SPECS.size(); i++) {
            SettingSpec sp = ALL_SPECS.get(i);
            if (key.equals(sp.key)) {
                return sp;
            }
        }
        return null;
    }

    public static int indexOfOption(SettingSpec spec, String val) {
        if (spec == null || spec.options == null || val == null) return -1;
        String needle = val.trim();
        for (int i = 0; i < spec.options.length; i++) {
            if (spec.options[i].value.equals(needle)) {
                return i;
            }
        }
        return -1;
    }

    public static String stepChoice(SettingSpec spec, String currentVal, int delta) {
        if (spec == null || spec.options == null || spec.options.length == 0) {
            return currentVal;
        }
        int idx = indexOfOption(spec, currentVal);
        if (idx < 0) {
            idx = indexOfOption(spec, spec.defaultStr);
            if (idx < 0) idx = 0;
        }
        int next = idx + delta;
        if (next < 0) next = 0;
        if (next >= spec.options.length) next = spec.options.length - 1;
        return spec.options[next].value;
    }

    public static String displayLabel(SettingSpec spec, String val) {
        int idx = indexOfOption(spec, val);
        if (idx >= 0) {
            return spec.options[idx].longLabel;
        }
        return val != null ? val : "";
    }

    public static String parseAutoCalSummary(String rawText) {
        if (rawText == null || rawText.trim().length() == 0) {
            return "학습 데이터 없음 (주행 후 자동 저장)";
        }
        String srStr = null;
        String rSampStr = null;
        String offStr = null;
        String oSampStr = null;
        String[] lines = rawText.split("\\r?\\n");
        for (int i = 0; i < lines.length; i++) {
            String ln = lines[i];
            int eq = ln.indexOf('=');
            if (eq <= 0) continue;
            String k = ln.substring(0, eq).trim();
            String v = ln.substring(eq + 1).trim();
            if ("steer_ratio".equals(k)) srStr = v;
            else if ("ratio_samples".equals(k)) rSampStr = v;
            else if ("sas_offset_deg".equals(k)) offStr = v;
            else if ("offset_samples".equals(k)) oSampStr = v;
        }
        if (srStr == null && offStr == null) {
            return "학습 데이터 형식 오류";
        }
        try {
            double sr = srStr != null ? Double.parseDouble(srStr) : 13.3;
            int rn = rSampStr != null ? Integer.parseInt(rSampStr) : 0;
            double off = offStr != null ? Double.parseDouble(offStr) : 0.0;
            int on = oSampStr != null ? Integer.parseInt(oSampStr) : 0;
            return String.format(Locale.US, "조향비 %.2f (n=%d)\n영점 %+.2f° (n=%d)", sr, rn, off, on);
        } catch (Throwable ignored) {
            return "학습 데이터 파싱 대기";
        }
    }

    public static final class LearnStatus {
        public final String state;
        public final int step;
        public final String progress;
        public final String message;
        public final String gear;
        public final String sas;
        public final String whl;

        public LearnStatus(String state, int step, String progress, String message,
                           String gear, String sas, String whl) {
            this.state = state;
            this.step = step;
            this.progress = progress;
            this.message = message;
            this.gear = gear;
            this.sas = sas;
            this.whl = whl;
        }
    }

    public static LearnStatus parseCanLearnStatus(String rawText) {
        if (rawText == null || rawText.trim().length() == 0) {
            return new LearnStatus("WAITING", 0, "0/10", "후방카메라 서비스 응답 대기 중...", "pending", "pending", "pending");
        }
        String state = "WAITING";
        int step = 0;
        String progress = "0/10";
        String message = "";
        String gear = "pending";
        String sas = "pending";
        String whl = "pending";
        String[] lines = rawText.split("\\r?\\n");
        for (int i = 0; i < lines.length; i++) {
            String ln = lines[i];
            int eq = ln.indexOf('=');
            if (eq <= 0) continue;
            String k = ln.substring(0, eq).trim();
            String v = ln.substring(eq + 1).trim();
            if ("state".equals(k)) state = v;
            else if ("step".equals(k)) {
                try { step = Integer.parseInt(v); } catch (NumberFormatException ignored) {}
            } else if ("progress".equals(k)) progress = v;
            else if ("message".equals(k)) message = v;
            else if ("gear".equals(k)) gear = v;
            else if ("sas".equals(k)) sas = v;
            else if ("whl".equals(k)) whl = v;
        }
        return new LearnStatus(state, step, progress, message, gear, sas, whl);
    }

    public static String parseCanProfileSummary(String jsonText) {
        if (jsonText == null || jsonText.trim().length() == 0) {
            return "기본 감지 대기 (auto)";
        }
        String source = extractJsonScalar(jsonText, "source");
        String pid = extractJsonScalar(jsonText, "profile_id");
        String w = extractJsonScalar(jsonText, "fn_whl");
        String s = extractJsonScalar(jsonText, "fn_sas");
        String g = extractJsonScalar(jsonText, "fn_gear");
        String sign = extractJsonScalar(jsonText, "sas_sign");
        if (pid == null || pid.length() == 0) {
            return "프로파일 정보 대기";
        }
        String tag = ("learned".equalsIgnoreCase(source) || "learned".equalsIgnoreCase(pid)) ? "학습됨" : "자동감지";
        try {
            if (w != null && s != null && g != null) {
                int wi = Integer.parseInt(w);
                int si = Integer.parseInt(s);
                int gi = Integer.parseInt(g);
                int sg = (sign != null && Integer.parseInt(sign) < 0) ? -1 : 1;
                String signSuffix = sg < 0 ? " (SAS반전)" : "";
                return String.format(Locale.US, "%s: %s%s\nW 0x%02X · S 0x%02X · G 0x%02X",
                        tag, pid, signSuffix, wi, si, gi);
            }
        } catch (NumberFormatException ignored) {
        }
        return tag + ": " + pid;
    }

    private static String extractJsonScalar(String json, String key) {
        String needle = "\"" + key + "\"";
        int idx = json.indexOf(needle);
        if (idx < 0) return null;
        int colon = json.indexOf(':', idx + needle.length());
        if (colon < 0) return null;
        int i = colon + 1;
        int n = json.length();
        while (i < n && json.charAt(i) <= ' ') i++;
        if (i >= n) return null;
        if (json.charAt(i) == '"') {
            int end = json.indexOf('"', i + 1);
            return end > i ? json.substring(i + 1, end) : null;
        }
        int start = i;
        while (i < n) {
            char c = json.charAt(i);
            if (c == ',' || c == '}' || c <= ' ') break;
            i++;
        }
        return i > start ? json.substring(start, i) : null;
    }
}
