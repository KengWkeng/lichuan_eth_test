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
class QPlainTextEdit;
class QPushButton;
class QSpinBox;
class QTableWidget;
class QTimer;
class QWidget;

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
};

#endif
