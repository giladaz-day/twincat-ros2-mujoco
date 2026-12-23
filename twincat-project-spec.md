# מבנה פרויקט TwinCAT ל־C6030-0060

## מטרה

פרויקט TwinCAT אחד על ה־C6030-0060, עם רישיון PLC בלבד וללא תלות ב־NC. הפרויקט מקבל פקודות מ־ROS 2 דרך ADS, מבצע בקרת זמן־אמת, בודק גבולות ובטיחות, מריץ אומדן מצב מהיר, ומחזיר מצב ודיאגנוסטיקה ל־ROS.

## חלוקת אחריות

### TwinCAT על C6030

- זמן־אמת ומחזורי בקרה.
- מכונת מצבים ובטיחות.
- watchdog מול ROS.
- גבולות מיקום, מהירות ותאוצה.
- אינטרפולציה פשוטה של trajectory.
- צירים וירטואליים בהתחלה, EtherCAT אמיתי בהמשך.
- Kalman prediction ו־update מאנקודר.
- דיאגנוסטיקה, שגיאות ו־event log.

### ROS 2 על הלפטופ

- MuJoCo וסימולציה.
- תכנון trajectory.
- מצלמה ו־LiDAR סינתטיים.
- תיקון Kalman איטי ממצלמה.
- רישום נתונים, גרפים וממשק משתמש.
- שליחת heartbeat ופקודות דרך ADS.

## מבנה הפרויקט

```text
TwinCAT Project
├─ System
│  ├─ Target: C6030-0060
│  ├─ Tasks
│  └─ License: PLC only, no NC dependency
├─ I/O
│  ├─ EtherCAT master, disabled or empty in phase 1
│  └─ Virtual axes in phase 1
├─ PLC Project
│  ├─ MAIN
│  ├─ GVL_Interface
│  ├─ GVL_Config
│  ├─ GVL_Diagnostics
│  ├─ DUTs
│  │  ├─ ST_RosCommand
│  │  ├─ ST_RosStatus
│  │  ├─ ST_AxisCommand
│  │  ├─ ST_AxisState
│  │  ├─ ST_TrajectoryPoint
│  │  └─ E_SystemState
│  ├─ FB_StateMachine
│  ├─ FB_Watchdog
│  ├─ FB_AxisVirtual
│  ├─ FB_TrajectoryInterpolator
│  ├─ FB_LimitChecker
│  ├─ FB_KalmanAxis
│  ├─ FB_AdsInterface
│  └─ FB_Diagnostics
└─ Scope / Data logging
```

## משימות וקצבים מוצעים

| משימה | קצב התחלתי | תפקיד |
|---|---:|---|
| PlcTask | 1ms | מכונת מצבים, גבולות, watchdog, צירים וירטואליים |
| KalmanTask | 1–2ms | prediction ו־update מאנקודר לכל ציר |
| CommsTask | 10ms | קריאת פקודות ADS, הכנת סטטוס, דיאגנוסטיקה |
| SlowTask | 100ms | סטטיסטיקות, event log, טמפרטורה ומצב מערכת |

הקצבים הם נקודת התחלה. יש למדוד CPU load ו־jitter על ה־C6030-0060 לפני שמעלים קצב.

## ממשק ADS מול ROS

### ROS כותב ל־TwinCAT

```text
GVL_Interface.stCommand
├─ nSequence
├─ nHeartbeat
├─ eRequestedState
├─ bEnable
├─ bResetFault
├─ arTargetPosition[1..2]
├─ arTargetVelocity[1..2]
├─ fMaxVelocity
├─ fMaxAcceleration
└─ stCameraCorrection
```

### TwinCAT מחזיר ל־ROS

```text
GVL_Interface.stStatus
├─ nSequenceEcho
├─ nCycleCounter
├─ tPlcTime
├─ eSystemState
├─ bReady
├─ bFault
├─ nFaultCode
├─ arActualPosition[1..2]
├─ arActualVelocity[1..2]
├─ arEstimatedPosition[1..2]
├─ arEstimatedVelocity[1..2]
├─ fTrackingError
└─ stDiagnostics
```

כל פקודה כוללת sequence number. TwinCAT מתעלם מפקודה ישנה או כפולה ומחזיר echo כדי ש־ROS יוכל למדוד latency ולאתר אובדן.

## מכונת מצבים

```text
INIT
  -> DISABLED
  -> READY
  -> RUNNING
  -> STOPPING
  -> READY

Any state -> FAULT
FAULT -> DISABLED only after reset and fault cleared
```

מצבים:

- `INIT`: בדיקת קונפיגורציה ורישיונות.
- `DISABLED`: אין תנועה, ממתין ל־enable.
- `READY`: מוכן לקבל trajectory.
- `RUNNING`: מבצע תנועה ובודק גבולות בכל מחזור.
- `STOPPING`: האטה מבוקרת לעצירה.
- `FAULT`: עצירה בטוחה, נדרש reset מפורש.

## רכיבי PLC

### FB_StateMachine

מנהל מעברים, enable, reset, fault ו־safe stop. לא מבצע תנועה בעצמו.

### FB_Watchdog

בודק heartbeat מ־ROS. אם לא התקבל heartbeat בתוך זמן מוגדר, למשל 250ms בשלב ראשון, המערכת עוברת ל־STOPPING או FAULT לפי מצב התנועה.

### FB_AxisVirtual

מדמה ציר עם מיקום, מהירות, תאוצה, גבולות, רעש אנקודר ו־bias. זה מאפשר לפתח את כל המערכת לפני חיבור מנועים.

### FB_TrajectoryInterpolator

מקבל נקודות יעד או trajectory ומייצר פקודת מיקום/מהירות בכל מחזור, עם מגבלות velocity, acceleration ו־jerk בסיסי.

### FB_LimitChecker

בודק גבולות מפרק, מהירות, תאוצה, שגיאת מעקב וקפיצות לא סבירות בפקודה.

### FB_KalmanAxis

אומדן מצב לכל ציר:

```text
x = [position, velocity, encoder_bias]
```

ה־PLC מריץ prediction ו־update מאנקודר בקצב גבוה. תיקון מצלמה מ־ROS מגיע בקצב נמוך עם timestamp ומתקבל רק אם הוא חדש ולא חורג מגבול סבירות.

### FB_AdsInterface

מרכז את כל הסימבולים ש־ROS קורא וכותב, בודק sequence, מעתיק פקודות למבנים פנימיים ומכין סטטוס.

### FB_Diagnostics

אוסף fault code, זמן תקלה, מצב אחרון, CPU load אם זמין, cycle counter, watchdog age ו־tracking error מקסימלי.

## שלבי בנייה

### שלב 1: תקשורת בלבד

- GVL_Interface עם command/status.
- heartbeat ו־sequence echo.
- מדידת latency ו־jitter מ־ROS.

### שלב 2: בטיחות וצירים וירטואליים

- מכונת מצבים.
- watchdog.
- שני צירים וירטואליים עם גבולות.
- safe stop כש־ROS מפסיק לשלוח heartbeat.

### שלב 3: trajectory

- אינטרפולציה פשוטה.
- מגבלות מהירות ותאוצה.
- שגיאת מעקב ו־settling.

### שלב 4: Kalman

- אנקודר סינתטי עם רעש ו־bias.
- prediction/update ב־PLC.
- תיקון מצלמה איטי מ־ROS.

### שלב 5: חיישנים ובטיחות סביבתית

- ROS שולח מרחק מכשול מ־LiDAR סינתטי.
- TwinCAT מאט או עוצר לפי סף מרחק ומצב מערכת.

### שלב 6: חומרה אמיתית, אם תהיה

- החלפת FB_AxisVirtual בממשק EtherCAT לדרייבר.
- שמירת אותו ממשק פקודות וסטטוס מול ROS.
- בדיקת גבולות, E-stop ו־watchdog לפני תנועה.

## מה לא נכנס לפרויקט בהתחלה

- NC axes.
- MoveIt בתוך TwinCAT.
- ROS על ה־C6030.
- החלטות בטיחות סופיות ב־ROS.
- תנועה בחומרה אמיתית לפני watchdog וגבולות מוכחים בסימולציה.
