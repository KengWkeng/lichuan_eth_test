#ifndef LC402_MAINWINDOW_H
#define LC402_MAINWINDOW_H

#include "lc402_ipc.h"

#include <QFile>
#include <QMainWindow>
#include <QProcess>
#include <QString>
#include <QVector>

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QSpinBox;
class QTabWidget;
class QTableWidget;
class QTimer;
class QWidget;
class HandwheelDial;

struct LcMapEntry {
    quint16 index = 0;
    quint8 sub = 0;
    quint8 bits = 0;
    QString name;
};

struct LcMapGroup {
    quint16 index = 0;
    bool assigned = false;
    QVector<LcMapEntry> entries;
};

struct LcSlave {
    quint16 position = 0;
    quint32 vendor = 0;
    quint32 product = 0;
    quint32 revision = 0;
    quint32 serial = 0;
    quint8 al = 0;
    QString name;
};

/* 界面进程。通过 POSIX 共享内存与 lc402_rt 通信，用 QProcess 启动/停止周期进程
   或 `lc402_rt --scan`。LC402_TOUCH_UI 下为 800×1280 竖屏分页：总线 / 伺服控制 /
   位置规划 / 日志；伺服页按钮吸在页脚，避免被挤出可见区。
   进入「位置规划」即锁定 CSP，限制当场写入；只有「下发并执行」才递增 planner_seq。
   离开该页清除 planner_enable，周期进程会取消轮廓并改回恒速靠近。
   「虚拟手轮」页同样锁定 CSP，当场写入 vmax/amax 并 hw_enable=1，把 demand
   同步到当前指令位置；只有转动圆盘才累加 demand。与位置规划互斥。 */
class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

private:
    bool ensureShm();
    void scanBus();
    void scanFinished(int code);
    void applyScan(const lc402_scan_t &scan);
    void slaveChanged();
    void pdoSelectionChanged(bool fromUser);
    void startCycle();
    void stopCycle();
    void poll();
    void goalClicked();
    void faultReset();
    void confirmParams();
    void triggerProfile();
    void stepPosition(int direction);
    void setJog(int direction);
    QWidget *buildPlannerPage(QWidget *parent);
    void plannerTabChanged(int index);
    void setPlannerPageActive(bool active);
    void writePlannerLimits();
    void startPlannerMove();
    void stopPlannerMove();
    void updatePlannerFeedback(const lc402_status_t &status);
    QWidget *buildHandwheelPage(QWidget *parent);
    void setHandwheelPageActive(bool active);
    void writeHandwheelLimits();
    void applyHandwheelGear(int gear, bool fromManual);
    void applyManualHandwheelGear();
    void onHandwheelTurns(double turns);
    void stopHandwheelMove();
    void syncHandwheelDemandFromStatus();
    void updateHandwheelFeedback(const lc402_status_t &status);
    void refreshHandwheelGearLabels();

    uint32_t monotonicMs() const;
    uint32_t effectiveMap() const;
    int selectedSlaveIndex() const;
    const LcMapGroup *selectedGroup(bool rx) const;
    QString applyDraft(bool commit);
    void publishCommand();
    bool adoptCommand();
    void updateParamVisibility();
    void updateHint();
    void fillPdoTable();
    void refreshDirty();
    void updateMachineButtons();
    void setCommConfigEnabled(bool enabled);
    QString appliedSummary() const;
    bool motionAllowed(uint16_t object) const;
    void appendLog(const QString &source, const QString &text);
    void drainRtLog();
    void openIghLog();
    void pollIgh();
    void rememberAppliedText();

    lc402_shm_t *m_shm = nullptr;
    lc402_command_t m_cmd{};
    QProcess m_rt;
    QProcess m_scan;
    QTimer *m_timer = nullptr;
    QFile m_logFile;
    QFile m_ighFile;
    QString m_logPath;
    qint64 m_ighPos = 0;
    uint32_t m_seenLog = 0;
    int m_pollTick = 0;
    bool m_updating = false;
    bool m_stopping = false;
    bool m_commandAdopted = false;
    bool m_haveGroups = false;
    bool m_masterActive = false;
    bool m_modeViaSdo = false;
    int m_modeDisplay = 0;
    uint16_t m_loadedPosition = 0;
    uint16_t m_assignedRx = 0;
    uint16_t m_assignedTx = 0;
    uint16_t m_ciaState = 0;
    QVector<LcSlave> m_slaves;
    QVector<LcMapGroup> m_rxGroups;
    QVector<LcMapGroup> m_txGroups;

    QLabel *m_identity = nullptr;
    QLabel *m_hint = nullptr;
    QComboBox *m_slave = nullptr;
    QComboBox *m_rxPdo = nullptr;
    QComboBox *m_txPdo = nullptr;
    QTableWidget *m_table = nullptr;
    QSpinBox *m_periodUs = nullptr;
    QCheckBox *m_dc = nullptr;
    QSpinBox *m_assign = nullptr;
    QSpinBox *m_shift = nullptr;
    QPushButton *m_scanBtn = nullptr;
    QPushButton *m_start = nullptr;
    QPushButton *m_stop = nullptr;
    QLabel *m_state = nullptr;
    QLabel *m_words = nullptr;
    QLabel *m_motion = nullptr;
    QLabel *m_bus = nullptr;
    QLabel *m_detail = nullptr;
    QLabel *m_applied = nullptr;
    QComboBox *m_mode = nullptr;
    QPushButton *m_halt = nullptr;
    QCheckBox *m_ppImmediate = nullptr;
    QSpinBox *m_targetPos = nullptr;
    QSpinBox *m_profileVel = nullptr;
    QSpinBox *m_targetVel = nullptr;
    QSpinBox *m_targetTorque = nullptr;
    QSpinBox *m_limPos = nullptr;
    QSpinBox *m_limNeg = nullptr;
    QSpinBox *m_step = nullptr;
    QLabel *m_posLabel = nullptr;
    QLabel *m_profLabel = nullptr;
    QLabel *m_velLabel = nullptr;
    QLabel *m_trqLabel = nullptr;
    QLabel *m_limPosLabel = nullptr;
    QLabel *m_limNegLabel = nullptr;
    QLabel *m_ppLabel = nullptr;
    QLabel *m_stepLabel = nullptr;
    QPushButton *m_confirm = nullptr;
    QPushButton *m_stepNeg = nullptr;
    QPushButton *m_stepPos = nullptr;
    QPushButton *m_jogNeg = nullptr;
    QPushButton *m_jogPos = nullptr;
    QPushButton *m_ppGo = nullptr;
    QPushButton *m_btnDisable = nullptr;
    QPushButton *m_btnShutdown = nullptr;
    QPushButton *m_btnSwitchOn = nullptr;
    QPushButton *m_btnEnable = nullptr;
    QPushButton *m_btnQuick = nullptr;
    QPushButton *m_btnFault = nullptr;
    QPlainTextEdit *m_logView = nullptr;
    QTabWidget *m_tabs = nullptr;
    int m_plannerTabIndex = -1;
    bool m_plannerPageActive = false;
    QLabel *m_plannerLock = nullptr;
    QLabel *m_plannerHint = nullptr;
    QComboBox *m_plannerPref = nullptr;
    QSpinBox *m_plannerTarget = nullptr;
    QSpinBox *m_plannerVmax = nullptr;
    QSpinBox *m_plannerAmax = nullptr;
    QSpinBox *m_plannerJmax = nullptr;
    QPushButton *m_plannerGo = nullptr;
    QPushButton *m_plannerStop = nullptr;
    QLabel *m_plannerState = nullptr;
    QLabel *m_plannerActual = nullptr;
    QLabel *m_plannerCmd = nullptr;
    QLabel *m_plannerVel = nullptr;
    QLabel *m_plannerShape = nullptr;
    QLabel *m_plannerReason = nullptr;
    int m_hwTabIndex = -1;
    bool m_hwPageActive = false;
    bool m_hwStopPending = false;
    double m_hwPulseFrac = 0.0;
    HandwheelDial *m_hwDial = nullptr;
    QPushButton *m_hwGear1 = nullptr;
    QPushButton *m_hwGear10 = nullptr;
    QLineEdit *m_hwGearEdit = nullptr;
    QPushButton *m_hwGearApply = nullptr;
    QLabel *m_hwGearError = nullptr;
    QLabel *m_hwGearLabel = nullptr;
    QSpinBox *m_hwVmax = nullptr;
    QSpinBox *m_hwAmax = nullptr;
    QPushButton *m_hwStop = nullptr;
    QLabel *m_hwLock = nullptr;
    QLabel *m_hwHint = nullptr;
    QLabel *m_hwState = nullptr;
    QLabel *m_hwDemand = nullptr;
    QLabel *m_hwCmd = nullptr;
    QLabel *m_hwLag = nullptr;
    QLabel *m_hwVel = nullptr;
};

#endif
