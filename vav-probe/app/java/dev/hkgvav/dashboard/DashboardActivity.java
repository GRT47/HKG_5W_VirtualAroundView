package dev.hkgvav.dashboard;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import hmgapi.client.HmgApi;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.atomic.AtomicInteger;
import org.json.JSONObject;

/**
 * Standalone Gen5W automotive settings dashboard (1920x720 landscape, KitKat API 19)
 * backed by hmgapi.client.HmgApi so every change persists and applies live without reboot.
 */
public final class DashboardActivity extends Activity {
    private static final String AUTO_CAL_PATH = "/data/hmgapi/public/vav_probe/auto_cal.txt";
    private static final String AUTO_CAN_PROFILE_PATH = "/data/hmgapi/public/vav_probe/auto_can_profile.json";
    private static final String CAN_LEARN_STATUS_PATH = "/data/hmgapi/public/vav_probe/can_learn_status.txt";
    private static final long LEARN_POLL_MS = 500L;
    private static final String APP_VERSION = "v0.5.23";

    private static final int COL_BG = Color.parseColor("#0B1017");
    private static final int COL_HEADER = Color.parseColor("#111824");
    private static final int COL_RAIL = Color.parseColor("#101722");
    private static final int COL_CARD = Color.parseColor("#151F2D");
    private static final int COL_CARD_BORDER = Color.parseColor("#243347");
    private static final int COL_BTN_DARK = Color.parseColor("#1D2A3B");
    private static final int COL_BTN_BORDER = Color.parseColor("#2E4057");
    private static final int COL_ACCENT = Color.parseColor("#23E4C5");
    private static final int COL_ACCENT_DARK = Color.parseColor("#0A161F");
    private static final int COL_WARN = Color.parseColor("#F59E0B");
    private static final int COL_ERR = Color.parseColor("#F87171");
    private static final int COL_TEXT = Color.parseColor("#EDF3FA");
    private static final int COL_SUBTEXT = Color.parseColor("#8CA2BA");
    private static final int COL_MUTED = Color.parseColor("#566A80");

    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final ExecutorService ioExecutor = Executors.newSingleThreadExecutor(new ThreadFactory() {
        @Override
        public Thread newThread(Runnable r) {
            Thread t = new Thread(r, "vav-dash-io");
            t.setDaemon(true);
            return t;
        }
    });
    private final AtomicInteger saveSeq = new AtomicInteger(0);
    private final Map<String, Object> values = DashboardModel.defaultsMap();

    private int activeCategory = DashboardModel.CAT_TUNING;
    private boolean apiAvailable = false;

    private TextView statusPill;
    private TextView autoCalView;
    private TextView canProfileView;
    private ScrollView cardScroll;
    private LinearLayout cardGridContainer;
    private final Button[] navButtons = new Button[DashboardModel.CATEGORY_TITLES.length];
    private AlertDialog learnDialog;
    private TextView learnProgressView;
    private TextView learnMessageView;
    private TextView learnDetailView;
    private boolean learnPolling;
    private long learnBaselineMtime = -1L;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        buildContentView();
        renderActiveCategory();
        loadFromHmgApi();
    }

    @Override
    protected void onResume() {
        super.onResume();
        loadFromHmgApi();
    }

    @Override
    protected void onDestroy() {
        stopLearnPolling();
        dismissLearnDialog();
        super.onDestroy();
        ioExecutor.shutdownNow();
    }

    private int dp(int v) {
        return Math.round(TypedValue.applyDimension(
                TypedValue.COMPLEX_UNIT_DIP, v, getResources().getDisplayMetrics()));
    }

    private static GradientDrawable roundedBox(int fillColor, int radiusPx, int strokePx, int strokeColor) {
        GradientDrawable d = new GradientDrawable();
        d.setColor(fillColor);
        d.setCornerRadius(radiusPx);
        if (strokePx > 0) {
            d.setStroke(strokePx, strokeColor);
        }
        return d;
    }

    @SuppressWarnings("deprecation")
    private static void setBg(View v, GradientDrawable d) {
        v.setBackgroundDrawable(d);
    }

    private void buildContentView() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(COL_BG);
        root.setLayoutParams(new ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));

        // 1) Top Header Bar
        LinearLayout header = new LinearLayout(this);
        header.setOrientation(LinearLayout.HORIZONTAL);
        header.setGravity(Gravity.CENTER_VERTICAL);
        header.setBackgroundColor(COL_HEADER);
        header.setPadding(dp(18), dp(8), dp(18), dp(8));
        LinearLayout.LayoutParams headerLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(56));
        root.addView(header, headerLp);

        View accentDot = new View(this);
        setBg(accentDot, roundedBox(COL_ACCENT, dp(6), 0, 0));
        LinearLayout.LayoutParams dotLp = new LinearLayout.LayoutParams(dp(12), dp(12));
        dotLp.rightMargin = dp(10);
        header.addView(accentDot, dotLp);

        TextView titleView = new TextView(this);
        titleView.setText("Virtual Around View");
        titleView.setTextColor(COL_TEXT);
        titleView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 18);
        titleView.setTypeface(Typeface.DEFAULT_BOLD);
        header.addView(titleView);

        TextView verView = new TextView(this);
        verView.setText(APP_VERSION);
        verView.setTextColor(COL_ACCENT);
        verView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        verView.setTypeface(Typeface.DEFAULT_BOLD);
        verView.setPadding(dp(10), dp(3), dp(10), dp(3));
        setBg(verView, roundedBox(COL_BTN_DARK, dp(8), dp(1), COL_ACCENT));
        LinearLayout.LayoutParams verLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        verLp.leftMargin = dp(10);
        header.addView(verView, verLp);

        statusPill = new TextView(this);
        statusPill.setText("HMG-API 연결 확인 중...");
        statusPill.setTextColor(COL_SUBTEXT);
        statusPill.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        statusPill.setTypeface(Typeface.DEFAULT_BOLD);
        statusPill.setPadding(dp(12), dp(5), dp(12), dp(5));
        setBg(statusPill, roundedBox(COL_BTN_DARK, dp(10), dp(1), COL_BTN_BORDER));
        LinearLayout.LayoutParams statusLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        statusLp.leftMargin = dp(16);
        header.addView(statusPill, statusLp);

        View spacer = new View(this);
        header.addView(spacer, new LinearLayout.LayoutParams(0, 1, 1f));

        Button refreshBtn = makeHeaderButton("새로고침", COL_BTN_DARK, COL_TEXT, COL_BTN_BORDER);
        refreshBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                loadFromHmgApi();
            }
        });
        header.addView(refreshBtn);

        Button resetBtn = makeHeaderButton("기본값 복원", COL_BTN_DARK, COL_WARN, COL_BTN_BORDER);
        LinearLayout.LayoutParams resetLp = (LinearLayout.LayoutParams) resetBtn.getLayoutParams();
        resetLp.leftMargin = dp(8);
        resetBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                confirmResetDefaults();
            }
        });
        header.addView(resetBtn);

        Button closeBtn = makeHeaderButton("닫기", COL_BTN_DARK, COL_TEXT, COL_BTN_BORDER);
        LinearLayout.LayoutParams closeLp = (LinearLayout.LayoutParams) closeBtn.getLayoutParams();
        closeLp.leftMargin = dp(8);
        closeBtn.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                finish();
            }
        });
        header.addView(closeBtn);

        View divider = new View(this);
        divider.setBackgroundColor(COL_CARD_BORDER);
        root.addView(divider, new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, 1));

        // 2) Main Split Body: Left Category Rail + Right 2-Column Scrollable Grid
        LinearLayout body = new LinearLayout(this);
        body.setOrientation(LinearLayout.HORIZONTAL);
        root.addView(body, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, 0, 1f));

        LinearLayout rail = new LinearLayout(this);
        rail.setOrientation(LinearLayout.VERTICAL);
        rail.setBackgroundColor(COL_RAIL);
        rail.setPadding(dp(12), dp(14), dp(12), dp(14));
        body.addView(rail, new LinearLayout.LayoutParams(
                dp(210), ViewGroup.LayoutParams.MATCH_PARENT));

        for (int i = 0; i < DashboardModel.CATEGORY_TITLES.length; i++) {
            final int catIdx = i;
            Button nb = new Button(this);
            nb.setText(DashboardModel.CATEGORY_TITLES[i]);
            nb.setTextSize(TypedValue.COMPLEX_UNIT_SP, 15);
            nb.setTypeface(Typeface.DEFAULT_BOLD);
            nb.setGravity(Gravity.LEFT | Gravity.CENTER_VERTICAL);
            nb.setPadding(dp(16), 0, dp(14), 0);
            LinearLayout.LayoutParams nLp = new LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, dp(58));
            nLp.bottomMargin = dp(10);
            nb.setOnClickListener(new View.OnClickListener() {
                @Override
                public void onClick(View v) {
                    if (activeCategory != catIdx) {
                        activeCategory = catIdx;
                        updateNavButtons();
                        renderActiveCategory();
                    }
                }
            });
            navButtons[i] = nb;
            rail.addView(nb, nLp);
        }

        View railFlex = new View(this);
        rail.addView(railFlex, new LinearLayout.LayoutParams(1, 0, 1f));

        LinearLayout calCard = new LinearLayout(this);
        calCard.setOrientation(LinearLayout.VERTICAL);
        calCard.setPadding(dp(12), dp(10), dp(12), dp(10));
        setBg(calCard, roundedBox(COL_CARD, dp(10), dp(1), COL_CARD_BORDER));
        LinearLayout.LayoutParams calLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        rail.addView(calCard, calLp);

        TextView calTitle = new TextView(this);
        calTitle.setText("자동 학습 상태");
        calTitle.setTextColor(COL_ACCENT);
        calTitle.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        calTitle.setTypeface(Typeface.DEFAULT_BOLD);
        calCard.addView(calTitle);

        autoCalView = new TextView(this);
        autoCalView.setText("불러오는 중...");
        autoCalView.setTextColor(COL_TEXT);
        autoCalView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        autoCalView.setPadding(0, dp(4), 0, dp(6));
        calCard.addView(autoCalView);

        TextView canTitle = new TextView(this);
        canTitle.setText("CAN 프로파일");
        canTitle.setTextColor(COL_ACCENT);
        canTitle.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        canTitle.setTypeface(Typeface.DEFAULT_BOLD);
        calCard.addView(canTitle);

        canProfileView = new TextView(this);
        canProfileView.setText("불러오는 중...");
        canProfileView.setTextColor(COL_TEXT);
        canProfileView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        canProfileView.setPadding(0, dp(3), 0, dp(6));
        calCard.addView(canProfileView);

        TextView noteView = new TextView(this);
        noteView.setText("변경 즉시 저장 · 재부팅 불필요");
        noteView.setTextColor(COL_SUBTEXT);
        noteView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 11);
        calCard.addView(noteView);

        View vDiv = new View(this);
        vDiv.setBackgroundColor(COL_CARD_BORDER);
        body.addView(vDiv, new LinearLayout.LayoutParams(1, ViewGroup.LayoutParams.MATCH_PARENT));

        cardScroll = new ScrollView(this);
        cardScroll.setFillViewport(true);
        cardScroll.setBackgroundColor(COL_BG);
        body.addView(cardScroll, new LinearLayout.LayoutParams(
                0, ViewGroup.LayoutParams.MATCH_PARENT, 1f));

        cardGridContainer = new LinearLayout(this);
        cardGridContainer.setOrientation(LinearLayout.VERTICAL);
        cardGridContainer.setPadding(dp(14), dp(14), dp(14), dp(14));
        cardScroll.addView(cardGridContainer, new ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        updateNavButtons();
        setContentView(root);
    }

    private Button makeHeaderButton(String label, int fill, int textColor, int border) {
        Button btn = new Button(this);
        btn.setText(label);
        btn.setTextColor(textColor);
        btn.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        btn.setTypeface(Typeface.DEFAULT_BOLD);
        btn.setPadding(dp(14), 0, dp(14), 0);
        setBg(btn, roundedBox(fill, dp(8), dp(1), border));
        btn.setLayoutParams(new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, dp(38)));
        return btn;
    }

    private void updateNavButtons() {
        for (int i = 0; i < navButtons.length; i++) {
            Button nb = navButtons[i];
            if (nb == null) continue;
            boolean sel = (i == activeCategory);
            setBg(nb, roundedBox(
                    sel ? COL_ACCENT : COL_BTN_DARK,
                    dp(10),
                    dp(1),
                    sel ? COL_ACCENT : COL_BTN_BORDER));
            nb.setTextColor(sel ? COL_ACCENT_DARK : COL_TEXT);
        }
    }

    private void renderActiveCategory() {
        cardGridContainer.removeAllViews();
        List<DashboardModel.SettingSpec> specs = DashboardModel.itemsForCategory(activeCategory);
        for (int i = 0; i < specs.size(); i += 2) {
            LinearLayout row = new LinearLayout(this);
            row.setOrientation(LinearLayout.HORIZONTAL);
            LinearLayout.LayoutParams rowLp = new LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
            rowLp.bottomMargin = dp(10);

            View leftCard = buildCardForSpec(specs.get(i));
            LinearLayout.LayoutParams lLp = new LinearLayout.LayoutParams(
                    0, ViewGroup.LayoutParams.MATCH_PARENT, 1f);
            lLp.rightMargin = dp(6);
            row.addView(leftCard, lLp);

            if (i + 1 < specs.size()) {
                View rightCard = buildCardForSpec(specs.get(i + 1));
                LinearLayout.LayoutParams rLp = new LinearLayout.LayoutParams(
                        0, ViewGroup.LayoutParams.MATCH_PARENT, 1f);
                rLp.leftMargin = dp(6);
                row.addView(rightCard, rLp);
            } else {
                View blank = new View(this);
                LinearLayout.LayoutParams bLp = new LinearLayout.LayoutParams(0, 1, 1f);
                bLp.leftMargin = dp(6);
                row.addView(blank, bLp);
            }

            cardGridContainer.addView(row, rowLp);
        }
        cardScroll.scrollTo(0, 0);
    }

    private View buildCardForSpec(final DashboardModel.SettingSpec spec) {
        LinearLayout card = new LinearLayout(this);
        card.setPadding(dp(14), dp(12), dp(14), dp(12));
        setBg(card, roundedBox(COL_CARD, dp(10), dp(1), COL_CARD_BORDER));

        if (spec.kind == DashboardModel.KIND_TOGGLE) {
            card.setOrientation(LinearLayout.HORIZONTAL);
            card.setGravity(Gravity.CENTER_VERTICAL);

            LinearLayout textCol = new LinearLayout(this);
            textCol.setOrientation(LinearLayout.VERTICAL);
            LinearLayout.LayoutParams tLp = new LinearLayout.LayoutParams(
                    0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            tLp.rightMargin = dp(10);
            card.addView(textCol, tLp);

            textCol.addView(makeCardTitle(spec.title));
            textCol.addView(makeCardSubtitle(spec.subtitle));

            boolean cur = readBoolValue(spec);
            final Button toggleBtn = new Button(this);
            applyToggleStyle(toggleBtn, cur);
            toggleBtn.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
            toggleBtn.setTypeface(Typeface.DEFAULT_BOLD);
            toggleBtn.setOnClickListener(new View.OnClickListener() {
                @Override
                public void onClick(View v) {
                    boolean next = !readBoolValue(spec);
                    if ("can_learn_mode".equals(spec.key)) {
                        if (next) {
                            confirmStartCanLearn(spec, toggleBtn);
                        } else {
                            values.put(spec.key, Boolean.FALSE);
                            applyToggleStyle(toggleBtn, false);
                            stopLearnPolling();
                            dismissLearnDialog();
                            persistSettingsAsync();
                        }
                    } else if ("can_profile_reset".equals(spec.key)) {
                        if (next) {
                            confirmResetCanProfile();
                        } else {
                            values.put(spec.key, Boolean.FALSE);
                            applyToggleStyle(toggleBtn, false);
                            persistSettingsAsync();
                        }
                    } else {
                        values.put(spec.key, Boolean.valueOf(next));
                        applyToggleStyle(toggleBtn, next);
                        persistSettingsAsync();
                    }
                }
            });
            card.addView(toggleBtn, new LinearLayout.LayoutParams(dp(92), dp(44)));
            return card;
        }

        card.setOrientation(LinearLayout.VERTICAL);
        card.addView(makeCardTitle(spec.title));
        card.addView(makeCardSubtitle(spec.subtitle));

        if (spec.kind == DashboardModel.KIND_STEPPER) {
            LinearLayout ctrlRow = new LinearLayout(this);
            ctrlRow.setOrientation(LinearLayout.HORIZONTAL);
            ctrlRow.setGravity(Gravity.CENTER_VERTICAL);
            LinearLayout.LayoutParams cLp = new LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
            cLp.topMargin = dp(10);
            card.addView(ctrlRow, cLp);

            final Button minusBtn = new Button(this);
            minusBtn.setText("−");
            minusBtn.setTextSize(TypedValue.COMPLEX_UNIT_SP, 20);
            minusBtn.setTypeface(Typeface.DEFAULT_BOLD);
            ctrlRow.addView(minusBtn, new LinearLayout.LayoutParams(dp(52), dp(42)));

            final TextView valView = new TextView(this);
            valView.setGravity(Gravity.CENTER);
            valView.setTextColor(COL_ACCENT);
            valView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
            valView.setTypeface(Typeface.DEFAULT_BOLD);
            valView.setPadding(dp(8), 0, dp(8), 0);
            ctrlRow.addView(valView, new LinearLayout.LayoutParams(
                    0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));

            final Button plusBtn = new Button(this);
            plusBtn.setText("+");
            plusBtn.setTextSize(TypedValue.COMPLEX_UNIT_SP, 20);
            plusBtn.setTypeface(Typeface.DEFAULT_BOLD);
            ctrlRow.addView(plusBtn, new LinearLayout.LayoutParams(dp(52), dp(42)));

            applyStepperUi(spec, readStrValue(spec), valView, minusBtn, plusBtn);

            minusBtn.setOnClickListener(new View.OnClickListener() {
                @Override
                public void onClick(View v) {
                    String next = DashboardModel.stepChoice(spec, readStrValue(spec), -1);
                    if (!next.equals(readStrValue(spec))) {
                        values.put(spec.key, next);
                        applyStepperUi(spec, next, valView, minusBtn, plusBtn);
                        persistSettingsAsync();
                    }
                }
            });
            plusBtn.setOnClickListener(new View.OnClickListener() {
                @Override
                public void onClick(View v) {
                    String next = DashboardModel.stepChoice(spec, readStrValue(spec), 1);
                    if (!next.equals(readStrValue(spec))) {
                        values.put(spec.key, next);
                        applyStepperUi(spec, next, valView, minusBtn, plusBtn);
                        persistSettingsAsync();
                    }
                }
            });
            return card;
        }

        // KIND_SEGMENTED
        LinearLayout segRow = new LinearLayout(this);
        segRow.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams sLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        sLp.topMargin = dp(10);
        card.addView(segRow, sLp);

        final int nOpts = spec.options.length;
        final Button[] segBtns = new Button[nOpts];
        String curVal = readStrValue(spec);
        for (int i = 0; i < nOpts; i++) {
            final DashboardModel.Option opt = spec.options[i];
            Button sb = new Button(this);
            sb.setText(opt.shortLabel);
            sb.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
            sb.setTypeface(Typeface.DEFAULT_BOLD);
            sb.setSingleLine(true);
            sb.setPadding(dp(4), 0, dp(4), 0);
            LinearLayout.LayoutParams bLp = new LinearLayout.LayoutParams(0, dp(42), 1f);
            if (i < nOpts - 1) bLp.rightMargin = dp(6);
            segBtns[i] = sb;
            applySegmentStyle(sb, opt.value.equals(curVal));
            sb.setOnClickListener(new View.OnClickListener() {
                @Override
                public void onClick(View v) {
                    if (!opt.value.equals(readStrValue(spec))) {
                        values.put(spec.key, opt.value);
                        for (int j = 0; j < nOpts; j++) {
                            applySegmentStyle(segBtns[j], spec.options[j].value.equals(opt.value));
                        }
                        persistSettingsAsync();
                    }
                }
            });
            segRow.addView(sb, bLp);
        }
        return card;
    }

    private TextView makeCardTitle(String txt) {
        TextView tv = new TextView(this);
        tv.setText(txt);
        tv.setTextColor(COL_TEXT);
        tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
        tv.setTypeface(Typeface.DEFAULT_BOLD);
        return tv;
    }

    private TextView makeCardSubtitle(String txt) {
        TextView tv = new TextView(this);
        tv.setText(txt);
        tv.setTextColor(COL_SUBTEXT);
        tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, 11);
        tv.setPadding(0, dp(2), 0, 0);
        return tv;
    }

    private void applyToggleStyle(Button btn, boolean on) {
        btn.setText(on ? "ON" : "OFF");
        btn.setTextColor(on ? COL_ACCENT_DARK : COL_SUBTEXT);
        setBg(btn, roundedBox(
                on ? COL_ACCENT : COL_BTN_DARK,
                dp(8),
                dp(1),
                on ? COL_ACCENT : COL_BTN_BORDER));
    }

    private void applySegmentStyle(Button btn, boolean selected) {
        btn.setTextColor(selected ? COL_ACCENT_DARK : COL_TEXT);
        setBg(btn, roundedBox(
                selected ? COL_ACCENT : COL_BTN_DARK,
                dp(8),
                dp(1),
                selected ? COL_ACCENT : COL_BTN_BORDER));
    }

    private void applyStepperUi(DashboardModel.SettingSpec spec, String val,
                                TextView valView, Button minusBtn, Button plusBtn) {
        valView.setText(DashboardModel.displayLabel(spec, val));
        int idx = DashboardModel.indexOfOption(spec, val);
        if (idx < 0) idx = 0;
        boolean canDec = idx > 0;
        boolean canInc = idx < spec.options.length - 1;
        minusBtn.setEnabled(canDec);
        minusBtn.setTextColor(canDec ? COL_TEXT : COL_MUTED);
        setBg(minusBtn, roundedBox(COL_BTN_DARK, dp(8), dp(1), canDec ? COL_BTN_BORDER : COL_CARD_BORDER));
        plusBtn.setEnabled(canInc);
        plusBtn.setTextColor(canInc ? COL_TEXT : COL_MUTED);
        setBg(plusBtn, roundedBox(COL_BTN_DARK, dp(8), dp(1), canInc ? COL_BTN_BORDER : COL_CARD_BORDER));
    }

    private boolean readBoolValue(DashboardModel.SettingSpec spec) {
        Object v = values.get(spec.key);
        if (v instanceof Boolean) return ((Boolean) v).booleanValue();
        if (v instanceof String) return Boolean.parseBoolean((String) v);
        return spec.defaultBool;
    }

    private String readStrValue(DashboardModel.SettingSpec spec) {
        Object v = values.get(spec.key);
        return v != null ? String.valueOf(v) : spec.defaultStr;
    }

    private void setStatus(final String text, final int color) {
        if (statusPill == null) return;
        statusPill.setText(text);
        statusPill.setTextColor(color);
    }

    private void confirmResetDefaults() {
        new AlertDialog.Builder(this)
                .setTitle("기본값 복원")
                .setMessage("모든 어라운드뷰 설정(" + DashboardModel.ALL_SPECS.size() + "개)과 저장된 CAN 학습/감지 프로파일을 기본값으로 되돌릴까요?")
                .setNegativeButton("취소", null)
                .setPositiveButton("복원", new DialogInterface.OnClickListener() {
                    @Override
                    public void onClick(DialogInterface dialog, int which) {
                        values.clear();
                        values.putAll(DashboardModel.defaultsMap());
                        triggerCanProfileReset();
                    }
                })
                .show();
    }

    private void confirmResetCanProfile() {
        new AlertDialog.Builder(this)
                .setTitle("CAN 프로파일 초기화")
                .setMessage("저장된 CAN 학습/감지 파일(auto_can_profile.json)을 삭제하고\n차량 CAN 자동 감지를 처음부터 다시 시작할까요?")
                .setNegativeButton("취소", null)
                .setPositiveButton("초기화", new DialogInterface.OnClickListener() {
                    @Override
                    public void onClick(DialogInterface dialog, int which) {
                        values.put("can_profile_mode", "auto");
                        triggerCanProfileReset();
                    }
                })
                .show();
    }

    private void triggerCanProfileReset() {
        values.put("can_profile_reset", Boolean.TRUE);
        renderActiveCategory();
        persistSettingsAsync();
        setStatus("CAN 프로파일 초기화 중...", COL_WARN);
        mainHandler.postDelayed(new Runnable() {
            @Override
            public void run() {
                if (isFinishing()) return;
                values.put("can_profile_reset", Boolean.FALSE);
                renderActiveCategory();
                persistSettingsAsync();
                ioExecutor.execute(new Runnable() {
                    @Override
                    public void run() {
                        final String summary = readCanProfileTextSafe();
                        mainHandler.post(new Runnable() {
                            @Override
                            public void run() {
                                if (isFinishing()) return;
                                if (canProfileView != null) {
                                    canProfileView.setText(summary);
                                }
                                setStatus("CAN 프로파일 초기화 완료 · 자동 재감지 대기", COL_ACCENT);
                            }
                        });
                    }
                });
            }
        }, 1200L);
    }

    private void loadFromHmgApi() {
        setStatus("HMG-API 불러오는 중...", COL_SUBTEXT);
        ioExecutor.execute(new Runnable() {
            @Override
            public void run() {
                final String autoCalSummary = readAutoCalTextSafe();
                final String canProfileSummary = readCanProfileTextSafe();
                HmgApi api = HmgApi.connect();
                final boolean avail = api.available();
                JSONObject raw = null;
                String errMsg = null;
                if (avail) {
                    try {
                        raw = api.settings();
                    } catch (Throwable t) {
                        errMsg = t.getMessage();
                    }
                }
                final JSONObject loaded = raw;
                final String finalErr = errMsg;
                mainHandler.post(new Runnable() {
                    @Override
                    public void run() {
                        if (isFinishing()) return;
                        apiAvailable = avail;
                        autoCalView.setText(autoCalSummary);
                        if (canProfileView != null) {
                            canProfileView.setText(canProfileSummary);
                        }
                        if (!avail) {
                            setStatus("HMG-API 미연결 (기본값 표시)", COL_ERR);
                            return;
                        }
                        if (loaded == null) {
                            setStatus("설정 로드 오류: " + (finalErr != null ? finalErr : "unknown"), COL_ERR);
                            return;
                        }
                        applyJsonToValues(loaded);
                        renderActiveCategory();
                        setStatus("HMG-API 연결됨 · 즉시 적용", COL_ACCENT);
                    }
                });
            }
        });
    }

    private void applyJsonToValues(JSONObject loaded) {
        Map<String, Object> merged = DashboardModel.defaultsMap();
        for (int i = 0; i < DashboardModel.ALL_SPECS.size(); i++) {
            DashboardModel.SettingSpec sp = DashboardModel.ALL_SPECS.get(i);
            Object v = loaded.opt(sp.key);
            if (v == null || v == JSONObject.NULL) continue;
            if (sp.kind == DashboardModel.KIND_TOGGLE) {
                if (v instanceof Boolean) {
                    merged.put(sp.key, v);
                } else {
                    merged.put(sp.key, Boolean.valueOf(Boolean.parseBoolean(String.valueOf(v))));
                }
            } else {
                merged.put(sp.key, String.valueOf(v));
            }
        }
        values.clear();
        values.putAll(merged);
    }

    private void persistSettingsAsync() {
        final int seq = saveSeq.incrementAndGet();
        final JSONObject payload = new JSONObject();
        try {
            for (int i = 0; i < DashboardModel.ALL_SPECS.size(); i++) {
                DashboardModel.SettingSpec sp = DashboardModel.ALL_SPECS.get(i);
                if (sp.kind == DashboardModel.KIND_TOGGLE) {
                    payload.put(sp.key, readBoolValue(sp));
                } else {
                    payload.put(sp.key, readStrValue(sp));
                }
            }
        } catch (Throwable t) {
            setStatus("직렬화 오류: " + t.getMessage(), COL_ERR);
            return;
        }
        setStatus("저장 중...", COL_WARN);
        ioExecutor.execute(new Runnable() {
            @Override
            public void run() {
                if (seq != saveSeq.get()) {
                    return;
                }
                HmgApi api = HmgApi.connect();
                if (!api.available()) {
                    mainHandler.post(new Runnable() {
                        @Override
                        public void run() {
                            if (!isFinishing() && seq == saveSeq.get()) {
                                apiAvailable = false;
                                setStatus("HMG-API 미연결 (저장 실패)", COL_ERR);
                                HmgApi.toast(DashboardActivity.this, "HMG-API 데몬에 연결할 수 없습니다");
                            }
                        }
                    });
                    return;
                }
                try {
                    api.saveSettings(payload);
                    mainHandler.post(new Runnable() {
                        @Override
                        public void run() {
                            if (!isFinishing() && seq == saveSeq.get()) {
                                apiAvailable = true;
                                setStatus("저장됨 · 즉시 적용", COL_ACCENT);
                            }
                        }
                    });
                } catch (final Throwable t) {
                    mainHandler.post(new Runnable() {
                        @Override
                        public void run() {
                            if (!isFinishing() && seq == saveSeq.get()) {
                                setStatus("저장 오류: " + t.getMessage(), COL_ERR);
                            }
                        }
                    });
                }
            }
        });
    }

    private final Runnable learnPollTask = new Runnable() {
        @Override
        public void run() {
            if (!learnPolling || isFinishing()) {
                return;
            }
            File sf = new File(CAN_LEARN_STATUS_PATH);
            long mtime = sf.isFile() ? sf.lastModified() : -1L;
            String raw = (sf.isFile()) ? readFileTextSafe(sf, 4096) : null;
            DashboardModel.LearnStatus st = DashboardModel.parseCanLearnStatus(raw);
            boolean fresh = (mtime > learnBaselineMtime) || "RUNNING".equals(st.state);
            if (fresh) {
                if (learnProgressView != null) {
                    learnProgressView.setText("진행 " + st.progress + "  ·  " + st.state);
                }
                if (learnMessageView != null) {
                    learnMessageView.setText(st.message);
                }
                if (learnDetailView != null) {
                    learnDetailView.setText("GEAR: " + st.gear + "\nSAS:  " + st.sas + "\nWHL:  " + st.whl);
                }
                if ("DONE".equals(st.state)) {
                    stopLearnPolling();
                    values.put("can_learn_mode", Boolean.FALSE);
                    values.put("can_profile_mode", "learned");
                    renderActiveCategory();
                    persistSettingsAsync();
                    if (canProfileView != null) {
                        canProfileView.setText(readCanProfileTextSafe());
                    }
                    setStatus("CAN 학습 완료 · 학습값 적용됨", COL_ACCENT);
                    return;
                }
                if ("FAILED".equals(st.state)) {
                    stopLearnPolling();
                    values.put("can_learn_mode", Boolean.FALSE);
                    renderActiveCategory();
                    persistSettingsAsync();
                    setStatus("CAN 학습 중단", COL_WARN);
                    return;
                }
            } else {
                if (learnProgressView != null) learnProgressView.setText("시작 준비 중...");
                if (learnMessageView != null) learnMessageView.setText("후방카메라 서비스에 학습 시작 요청 중...");
            }
            mainHandler.postDelayed(this, LEARN_POLL_MS);
        }
    };

    private void confirmStartCanLearn(final DashboardModel.SettingSpec spec, final Button toggleBtn) {
        new AlertDialog.Builder(this)
                .setTitle("CAN 학습 모드 주의")
                .setMessage("정차 상태에서 기어 변속(P→R→N→D→P)과 핸들 좌우 회전을 진행한 뒤, 마지막 단계에서 천천히 전진·후진을 진행합니다.\n\n"
                        + "• 반드시 전·후진 2~3m 이상 이동 가능한 안전한 평지에서 시작하세요.\n"
                        + "• 주변 장애물과 보행자를 확인한 뒤 진행하세요.\n"
                        + "• 진행 중 언제든지 취소할 수 있습니다.")
                .setNegativeButton("취소", null)
                .setPositiveButton("확인 후 시작", new DialogInterface.OnClickListener() {
                    @Override
                    public void onClick(DialogInterface dialog, int which) {
                        values.put(spec.key, Boolean.TRUE);
                        applyToggleStyle(toggleBtn, true);
                        learnBaselineMtime = new File(CAN_LEARN_STATUS_PATH).lastModified();
                        persistSettingsAsync();
                        showLearnDialogAndPoll();
                    }
                })
                .show();
    }

    private void showLearnDialogAndPoll() {
        dismissLearnDialog();
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        box.setPadding(dp(22), dp(18), dp(22), dp(14));
        box.setBackgroundColor(COL_CARD);

        learnProgressView = new TextView(this);
        learnProgressView.setText("시작 준비 중...");
        learnProgressView.setTextColor(COL_ACCENT);
        learnProgressView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
        learnProgressView.setTypeface(Typeface.DEFAULT_BOLD);
        box.addView(learnProgressView);

        learnMessageView = new TextView(this);
        learnMessageView.setText("정차 상태에서 기어 P→R→N→D→P, 핸들 좌우, 저속 전후진을 순서대로 진행합니다.\n후진(R) 화면 전환 시에도 상단 배너로 안내가 계속 표시됩니다.");
        learnMessageView.setTextColor(COL_TEXT);
        learnMessageView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 16);
        learnMessageView.setPadding(0, dp(10), 0, dp(12));
        box.addView(learnMessageView);

        learnDetailView = new TextView(this);
        learnDetailView.setText("GEAR: pending\nSAS:  pending\nWHL:  pending");
        learnDetailView.setTextColor(COL_SUBTEXT);
        learnDetailView.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        learnDetailView.setTypeface(Typeface.MONOSPACE);
        box.addView(learnDetailView);

        learnDialog = new AlertDialog.Builder(this)
                .setTitle("CAN 학습 모드")
                .setView(box)
                .setCancelable(false)
                .setNegativeButton("취소 / 닫기", new DialogInterface.OnClickListener() {
                    @Override
                    public void onClick(DialogInterface dialog, int which) {
                        stopLearnPolling();
                        if (readBoolValue(DashboardModel.findByKey("can_learn_mode"))) {
                            values.put("can_learn_mode", Boolean.FALSE);
                            renderActiveCategory();
                            persistSettingsAsync();
                        }
                        learnDialog = null;
                    }
                })
                .create();
        learnDialog.show();
        learnPolling = true;
        mainHandler.removeCallbacks(learnPollTask);
        mainHandler.post(learnPollTask);
    }

    private void stopLearnPolling() {
        learnPolling = false;
        mainHandler.removeCallbacks(learnPollTask);
    }

    private void dismissLearnDialog() {
        AlertDialog d = learnDialog;
        learnDialog = null;
        if (d != null) {
            try { d.dismiss(); } catch (Throwable ignored) {}
        }
    }

    private static String readAutoCalTextSafe() {
        return DashboardModel.parseAutoCalSummary(readFileTextSafe(new File(AUTO_CAL_PATH), 4096));
    }

    private static String readCanProfileTextSafe() {
        return DashboardModel.parseCanProfileSummary(readFileTextSafe(new File(AUTO_CAN_PROFILE_PATH), 8192));
    }

    private static String readFileTextSafe(File f, int maxBytes) {
        if (f == null || !f.isFile()) {
            return null;
        }
        FileInputStream fis = null;
        try {
            fis = new FileInputStream(f);
            ByteArrayOutputStream baos = new ByteArrayOutputStream();
            byte[] buf = new byte[512];
            int n;
            while ((n = fis.read(buf)) >= 0) {
                baos.write(buf, 0, n);
                if (baos.size() > maxBytes) break;
            }
            return baos.toString("UTF-8");
        } catch (Throwable ignored) {
            return null;
        } finally {
            if (fis != null) {
                try { fis.close(); } catch (Throwable ignored) {}
            }
        }
    }
}
