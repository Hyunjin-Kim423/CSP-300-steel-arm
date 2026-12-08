using System.Collections.Generic;
using TMPro;
using UnityEngine;

// Texts in Korean and English, and the matching font (AppSettings.language).
//   Loc.T("tab.scan")              -> "스캔" / "Scan"
//   Loc.F("menu.actions", 3)       -> "동작 3개" / "3 actions"
//   Loc.ApplyFont(text)            -> Korean font (NanumGothicBold SDF) in Korean, the default TMP font in English
public static class Loc
{
    // key -> { Korean, English }
    static readonly Dictionary<string, string[]> s_Texts = new Dictionary<string, string[]>
    {
        // settings menu
        { "settings.title", new[] { "설정", "Settings" } },
        { "settings.hint", new[] { "왼쪽 컨트롤러 메뉴 버튼으로\n열기 · 닫기", "Left controller menu button\nopens and closes" } },
        { "settings.reset", new[] { "설정 초기화", "Reset settings" } },
        { "tab.scan", new[] { "스캔", "Scan" } },
        { "tab.menu", new[] { "메뉴", "Menu" } },
        { "tab.display", new[] { "표시", "Display" } },
        { "tab.advanced", new[] { "고급 · 연결", "Advanced" } },
        { "tab.debug", new[] { "디버그", "Debug" } },

        // wrist menu tabs (SettingsMenu: Connection / Debug / Accessibility / View)
        { "tab.connection", new[] { "연결", "Connection" } },
        { "tab.accessibility", new[] { "접근성", "Accessibility" } },
        { "tab.view", new[] { "뷰", "View" } },
        { "conn.ros", new[] { "ROS 연결 상태", "ROS connection" } },
        { "conn.address", new[] { "IP · 포트", "IP · port" } },
        { "conn.quest", new[] { "VR 기기 시리얼", "Headset serial" } },
        { "conn.arm", new[] { "로봇 팔 하드웨어 ID", "Arm hardware ID" } },
        { "dbg.selected", new[] { "선택한 사물 · 위치", "Selected object" } },
        { "dbg.world", new[] { "월드", "world" } },
        { "dbg.ping", new[] { "핑", "Ping" } },
        { "dbg.manual", new[] { "수동 조작", "Manual control" } },
        { "man.title", new[] { "수동 조작", "Manual" } },
        { "man.subtitle", new[] { "팔이 안전한 속도로 따라옵니다", "The arm follows at a safe speed" } },
        { "man.dry", new[] { "시뮬레이션: 팔은 움직이지 않습니다", "Dry run: the arm does not move" } },
        { "man.noNode", new[] { "대시보드 5·6번 모드에서 동작합니다", "Needs dashboard mode 5 or 6" } },
        { "man.angle", new[] { "각도", "angle" } },
        { "man.motor", new[] { "모터", "motor" } },
        { "man.home", new[] { "처음 자세로", "Home pose" } },
        { "man.viewPan", new[] { "위 · 회전", "top · pan" } },
        { "man.viewRoll", new[] { "끝 · 손목 회전", "end · roll" } },
        { "man.viewGrip", new[] { "집게", "grip" } },
        { "man.pan", new[] { "회전", "Pan" } },
        { "man.lift", new[] { "어깨", "Lift" } },
        { "man.elbow", new[] { "팔꿈치", "Elbow" } },
        { "man.wrist", new[] { "손목", "Wrist" } },
        { "man.roll", new[] { "손목 회전", "Roll" } },
        { "man.grip", new[] { "집게", "Grip" } },
        { "dbg.armNoLock", new[] { "팔 기준: LOCK 전", "arm: not LOCKED yet" } },
        { "dbg.arm", new[] { "팔 기준", "arm" } },
        { "dbg.joints", new[] { "실시간 팔 각도", "Arm joint angles" } },
        { "dbg.joints.none", new[] { "팔 노드가 꺼져 있음", "Arm node is not running" } },
        { "dbg.tag", new[] { "AprilTag", "AprilTag" } },
        { "dbg.menuTuning", new[] { "Action menu tuning", "Action menu tuning" } },
        { "am.sent", new[] { "Sent: {0}", "Sent: {0}" } },
        { "tune.shape", new[] { "Shape", "Shape" } },
        { "tune.feel", new[] { "Feel", "Feel" } },
        { "tune.size", new[] { "Size", "Size" } },
        { "tune.style", new[] { "Style", "Style" } },
        { "tune.border", new[] { "Border width", "Border width" } },
        { "tune.corner", new[] { "Corner radius", "Corner radius" } },
        { "tune.depth", new[] { "Back plate depth", "Back plate depth" } },
        { "tune.inner", new[] { "Inner radius", "Inner radius" } },
        { "tune.thickness", new[] { "Ring thickness", "Ring thickness" } },
        { "tune.baseArc", new[] { "Arc for up to 3 actions", "Arc for up to 3 actions" } },
        { "tune.perAction", new[] { "Arc added per action", "Arc added per action" } },
        { "tune.gap", new[] { "Gap between actions", "Gap between actions" } },
        { "tune.cancelGap", new[] { "Gap below cancel", "Gap below cancel" } },
        { "tune.hold", new[] { "Hover hold (no flicker)", "Hover hold (no flicker)" } },
        { "tune.pop", new[] { "Hover pop-out", "Hover pop-out" } },
        { "tune.text", new[] { "Label size", "Label size" } },
        { "tune.scale", new[] { "Menu size", "Menu size" } },
        { "tune.reset", new[] { "Reset sizes", "Reset sizes" } },
        { "tune.close", new[] { "Close window", "Close window" } },
        { "conn.rescan", new[] { "Re-scan AprilTag", "Re-scan AprilTag" } },
        { "tag.look", new[] { "Look at the Tag", "Look at the Tag" } },
        { "tag.scanning", new[] { "Scanning...", "Scanning..." } },
        { "tag.holdStill", new[] { "Hold Still", "Hold Still" } },
        { "tag.error", new[] { "±{0} cm · {1}°", "±{0} cm · {1}°" } },
        { "acc.batLog", new[] { ".bat 로그 콘솔", ".bat log console" } },
        { "acc.batLog.desc", new[] { "PC 대시보드 상태표를 화면에 띄우기", "The PC dashboard's status table in view" } },
        { "acc.yoloLog", new[] { "YOLO 스캔 로그", "YOLO scan log" } },
        { "acc.yoloLog.desc", new[] { "앱의 [steelarm] 로그를 화면에 띄우기", "The app's [steelarm] log lines in view" } },
        { "acc.gizmo", new[] { "기즈모", "Gizmos" } },
        { "acc.gizmo.desc", new[] { "로봇 위치(LOCK)와 목표 지점 표시", "Robot base (LOCK) and target point" } },
        { "acc.ping", new[] { "표면 핑", "Surface ping" } },
        { "acc.ping.desc", new[] { "빈 곳을 선택하면 표면에 핑 찍기", "Select an empty spot to ping the surface" } },
        { "view.scan", new[] { "스캔 방식", "Scan mode" } },
        { "view.scan.desc", new[] { "버튼: A / X로 한 번씩 스캔", "Button: A / X scans once" } },
        { "view.style", new[] { "표시 방식", "Display" } },
        { "view.style.desc", new[] { "사물 표시 모양", "How objects are drawn" } },
        { "opt.cube", new[] { "바운딩 큐브", "Bounding cube" } },
        { "view.scanNow", new[] { "지금 스캔", "Scan now" } },
        { "view.clear", new[] { "Clear objects", "Clear objects" } },
        { "view.current", new[] { "현재: {0}", "Current: {0}" } },
        { "view.menuDistance", new[] { "사물 메뉴 거리", "Object menu distance" } },
        { "status.noDashboard", new[] { "대시보드 상태 없음", "No dashboard status" } },
        { "status.unknown", new[] { "알 수 없음", "Unknown" } },
        { "status.old", new[] { "(오래됨)", "(old)" } },
        { "tab.language", new[] { "언어", "Language" } },
        { "page.advanced", new[] { "고급 · 연결 상태", "Advanced · Connection" } },

        // scan
        { "scan.style", new[] { "표시 방식", "Highlight" } },
        { "scan.style.desc", new[] { "사물을 어떤 모양으로 표시할지", "How detected objects are drawn" } },
        { "opt.silhouette", new[] { "실루엣", "Silhouette" } },
        { "opt.box", new[] { "바운딩 박스", "Bounding box" } },
        { "scan.replace", new[] { "다시 스캔할 때", "When scanning again" } },
        { "scan.replace.desc", new[] { "이전 스캔 결과를 어디까지 지울지", "Which earlier results a new scan replaces" } },
        { "opt.inView", new[] { "보이는 곳만", "In view only" } },
        { "opt.all", new[] { "전체", "Everything" } },
        { "scan.wave", new[] { "스캔 파동 효과", "Scan wave" } },
        { "scan.wave.desc", new[] { "스캔할 때 주변 표면을 따라 퍼지는 빛", "Light spreading over surfaces while scanning" } },
        { "scan.waveIntensity", new[] { "파동 밝기", "Wave brightness" } },

        // menu
        { "menu.yaw", new[] { "좌우로 따라오는 최대 각도", "Follows the gaze sideways up to" } },
        { "menu.pitch", new[] { "위아래로 따라오는 최대 각도", "Follows the gaze up / down up to" } },
        { "menu.distance", new[] { "기본 거리 · 조이스틱으로도 조절", "Distance · also with the thumbstick" } },
        { "menu.mirror", new[] { "버튼 좌우 자동 전환", "Buttons switch sides" } },
        { "menu.mirror.desc", new[] { "버튼을 항상 사물 반대편에 두기", "Keep the buttons on the side away from the object" } },

        // display
        { "display.colors", new[] { "색상 조합", "Colors" } },
        { "display.colors.desc", new[] { "동작 있음 / 없음", "With actions / without" } },
        { "opt.greenRed", new[] { "초록 / 빨강", "Green / Red" } },
        { "opt.blueOrange", new[] { "파랑 / 주황", "Blue / Orange" } },
        { "display.fill", new[] { "채우기 투명도", "Fill opacity" } },
        { "display.width", new[] { "외곽선 두께", "Outline width" } },
        { "display.width.desc", new[] { "인식된 사물의 흰 외곽선", "White outline of detected objects" } },
        { "opt.thin", new[] { "얇게", "Thin" } },
        { "opt.normal", new[] { "보통", "Normal" } },
        { "opt.thick", new[] { "두껍게", "Thick" } },
        { "display.label", new[] { "사물 이름 라벨", "Object name label" } },
        { "display.label.desc", new[] { "메뉴를 열 때 사물 위에 이름 표시", "Show the name above the object when its menu opens" } },

        // advanced
        { "adv.scanMode", new[] { "스캔 방식", "Scan mode" } },
        { "adv.scanMode.desc", new[] { "버튼: A / X로 스캔 · 실시간: 계속 스캔", "Button: scan with A / X · Live: scan continuously" } },
        { "opt.button", new[] { "버튼", "Button" } },
        { "opt.live", new[] { "실시간", "Live" } },
        { "adv.tracking", new[] { "트래킹 사용", "Use tracking" } },
        { "adv.tracking.desc", new[] { "실시간 모드에서만 · 끊기면 일반 감지로 전환", "Live mode only · falls back to plain detections" } },
        { "adv.log", new[] { "화면 · 로그 패널", "View · Log panel" } },
        { "adv.log.desc", new[] { "[steelarm] 로그를 화면에 띄우기", "Show [steelarm] logs in view" } },
        { "dbg.hud", new[] { "화면 · 상태 HUD", "View · Status HUD" } },
        { "dbg.hud.desc", new[] { "PC 대시보드의 상태표 + 앱 상태를 화면에 띄우기", "PC dashboard status table + app values in view" } },
        { "dbg.logScan", new[] { "로그 · 스캔 통계", "Log · Scan statistics" } },
        { "dbg.logScan.desc", new[] { "몇 초마다 사물 수·결과 수를 로그로 출력", "Object and result counts every few seconds" } },
        { "dbg.logSelection", new[] { "로그 · 선택 사물", "Log · Selected object" } },
        { "dbg.logSelection.desc", new[] { "선택한 사물과 로봇에 보내는 위치를 로그로 출력", "Selected object and the point sent to the robot" } },
        { "dbg.gizmoRobot", new[] { "기즈모 · 로봇 위치 (LOCK)", "Gizmo · Robot base (LOCK)" } },
        { "dbg.gizmoRobot.desc", new[] { "LOCK으로 계산한 로봇 기준 좌표를 표시 · 실제 로봇과 겹치면 정상", "Robot frame from the LOCK · should sit on the real robot" } },
        { "dbg.gizmoTarget", new[] { "기즈모 · 목표 지점", "Gizmo · Target point" } },
        { "dbg.gizmoTarget.desc", new[] { "선택한 사물에서 로봇에 보내는 점을 표시", "The point sent to the robot for the selected object" } },
        { "status.ros", new[] { "ROS 연결", "ROS connection" } },
        { "status.connected", new[] { "연결됨", "Connected" } },
        { "status.error", new[] { "연결 오류", "Connection error" } },
        { "status.notStarted", new[] { "시작 전", "Not started" } },
        { "status.topic", new[] { "결과 토픽", "Result topic" } },
        { "status.scanTopic", new[] { "{0} · 버튼 스캔", "{0} · button scan" } },
        { "status.trackingTopic", new[] { "{0} · 트래킹", "{0} · tracking" } },
        { "status.detectionTopic", new[] { "{0} · 일반 감지", "{0} · detections" } },
        { "status.waiting", new[] { "결과 대기 중", "Waiting for results" } },
        { "status.last", new[] { "마지막 결과", "Last result" } },
        { "status.lastValue", new[] { "{0:0.0}초 전 · 사물 {1}개", "{0:0.0} s ago · {1} object(s)" } },
        { "status.none", new[] { "없음", "None" } },

        // language
        { "lang.title", new[] { "표시 언어", "Display language" } },
        { "lang.desc", new[] { "설정, 메뉴, 안내 문구의 언어", "Language of settings, menus and hints" } },

        // object menu
        { "menu.confidence", new[] { "신뢰도 {0:0.00}", "Confidence {0:0.00}" } },
        { "menu.actions", new[] { "동작 {0}개", "{0} actions" } },
        { "menu.action1", new[] { "동작 1개", "1 action" } },
        { "menu.noActions", new[] { "동작 없음", "No actions" } },

        // start
        { "start.hint", new[] { "B 또는 Y를 누르세요", "Press B or Y" } },
        { "start.hintTap", new[] { "B / Y 또는 누르기", "B / Y or tap" } },
    };

    public static bool IsKorean => AppSettings.Current.language == AppSettings.Language.Korean;

    public static string T(string key)
    {
        if (s_Texts.TryGetValue(key, out string[] texts))
            return texts[IsKorean ? 0 : 1];
        Debug.LogWarning("[steelarm] Missing text: " + key);
        return key;
    }

    public static string F(string key, params object[] args) => string.Format(T(key), args);

    // ---------- font ----------

    const string KoreanFontPath = "Fonts & Materials/NanumGothicBold SDF"; // under Assets/TextMesh Pro/Resources
    static TMP_FontAsset s_KoreanFont;
    static bool s_Searched;

    public static TMP_FontAsset KoreanFont
    {
        get
        {
            if (!s_Searched)
            {
                s_Searched = true;
                s_KoreanFont = Resources.Load<TMP_FontAsset>(KoreanFontPath);
                if (s_KoreanFont == null)
                    Debug.LogWarning($"[steelarm] Korean font not found at Resources/{KoreanFontPath}; Korean text may show as boxes.");
            }
            return s_KoreanFont;
        }
    }

    // Korean font in Korean (it also has Latin letters), the default TMP font in English.
    // forceKorean: for text that is always Korean (e.g. the "한국어" option).
    public static void ApplyFont(TMP_Text text, bool forceKorean = false)
    {
        if (text == null)
            return;
        TMP_FontAsset font = (IsKorean || forceKorean) && KoreanFont != null ? KoreanFont : TMP_Settings.defaultFontAsset;
        if (font != null && text.font != font)
            text.font = font;
    }

    public static void Set(TMP_Text text, string key)
    {
        if (text == null)
            return;
        text.text = T(key);
        ApplyFont(text);
    }
}
