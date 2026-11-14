#include "MainWindow.h"

#include "cia402.h"
#include "lc402_objects.h"
#include "traj_planner.h"
#include "HandwheelDial.h"

#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QFontDatabase>
#include <QFormLayout>
#include <QGridLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QTabBar>
#include <QTabWidget>
#include <QtGlobal>
#include <QSizePolicy>
#include <QFont>
#include <QSpinBox>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace {

void setRow(QWidget *label, QWidget *field, bool visible, bool enabled)
{
    if (label) {
        label->setVisible(visible);
    }
    if (field) {
        field->setVisible(visible);
        field->setEnabled(visible && enabled);
    }
}

QString modeName(int mode)
{
    switch (mode) {
    case LC402_MODE_PP: return QStringLiteral("PP 轮廓位置");
    case LC402_MODE_CSP: return QStringLiteral("CSP 周期同步位置");
    case LC402_MODE_CSV: return QStringLiteral("CSV 周期同步速度");
    case LC402_MODE_CST: return QStringLiteral("CST 周期同步转矩");
    default: return QString::number(mode);
    }
}

QString goalCommand(uint32_t goal)
{
    switch (goal) {
    case CIA402_GOAL_SWITCH_ON_DISABLED: return QStringLiteral("Disable voltage 0x0000");
    case CIA402_GOAL_READY: return QStringLiteral("Shutdown 0x0006");
    case CIA402_GOAL_SWITCHED_ON: return QStringLiteral("Switch on 0x0007");
    case CIA402_GOAL_OPERATION: return QStringLiteral("Enable operation 0x000F");
    case CIA402_GOAL_QUICK_STOP: return QStringLiteral("Quick stop 0x0002");
    default: return QStringLiteral("未知命令");
    }
}

QString accessText(bool rx, quint16 index, int mode)
{
    if (!rx) {
        return lc402_map_bit(index) ? QStringLiteral("读回") : QStringLiteral("不刷新");
    }
    if (index == 0x6040) {
        return QStringLiteral("状态机");
    }
    if (index == 0x6060) {
        return QStringLiteral("下发模式");
    }
    if (index == 0x60E0 || index == 0x60E1) {
        return QStringLiteral("下发限制");
    }
    if (index == 0x607F) {
        return mode == LC402_MODE_CSP ? QStringLiteral("按轮廓速度限制") : QStringLiteral("宽限速");
    }
    if (lc402_mode_setpoint(mode, index)) {
        return QStringLiteral("下发");
    }
    if (index == 0x607A) {
        return QStringLiteral("保持实际位置");
    }
    if (index == 0x60FF || index == 0x6071) {
        return QStringLiteral("写 0");
    }
    if (index == 0) {
        return QStringLiteral("填充");
    }
    return QStringLiteral("保持 0");
}

QString groupLabel(const LcMapGroup &group)
{
    QStringList names;
    for (const LcMapEntry &entry : group.entries) {
        if (entry.index == 0) {
            continue;
        }
        names << (entry.name.isEmpty() ? QStringLiteral("0x%1").arg(entry.index, 4, 16, QLatin1Char('0')) : entry.name);
        if (names.size() >= 6) {
            break;
        }
    }
    const bool fixed = (group.index >= 0x1700 && group.index <= 0x17FF)
        || (group.index >= 0x1B00 && group.index <= 0x1BFF);
    return QStringLiteral("0x%1  %2%3%4")
        .arg(group.index, 4, 16, QLatin1Char('0'))
        .arg(names.join(QStringLiteral(" ")))
        .arg(fixed ? QStringLiteral("  只读固定") : QString())
        .arg(group.assigned ? QStringLiteral("  （当前分配）") : QString());
}

bool isIghLine(const QString &line)
{
    return line.contains(QStringLiteral("EtherCAT"), Qt::CaseInsensitive)
        || line.contains(QStringLiteral("ec_master"));
}

int preferGroup(const QVector<LcMapGroup> &groups, uint16_t assigned)
{
    int fallback = 0;
    for (int i = 0; i < groups.size(); ++i) {
        if (assigned != 0 && groups.at(i).index == assigned) {
            return i;
        }
        if (groups.at(i).assigned) {
            fallback = i;
        }
    }
    return fallback;
}

} // namespace


#if defined(LC402_TOUCH_UI)
namespace {
constexpr int kTouchMinH = 52;
constexpr int kTouchMinW = 88;
constexpr int kTouchFontPx = 16;
constexpr int kJogMinH = 64;

void makeTouchButton(QPushButton *button, int minH = kTouchMinH, int minW = kTouchMinW)
{
    if (!button) {
        return;
    }
    button->setMinimumHeight(minH);
    button->setMinimumWidth(minW);
    button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QFont font = button->font();
    font.setPixelSize(kTouchFontPx);
    font.setBold(true);
    button->setFont(font);
    button->setStyleSheet(QStringLiteral(
        "QPushButton { padding: 10px 14px; border-radius: 8px; }"
        "QPushButton:pressed { background: #3a7bd5; color: white; }"
        "QPushButton:checked { background: #2f6fed; color: white; }"
        "QPushButton:disabled { color: #888; }"));
}

void makeTouchSpin(QSpinBox *box)
{
    if (!box) {
        return;
    }
    box->setMinimumHeight(48);
    box->setMinimumWidth(0);
    box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QFont font = box->font();
    font.setPixelSize(16);
    box->setFont(font);
}

void makeTouchCombo(QComboBox *box)
{
    if (!box) {
        return;
    }
    box->setMinimumHeight(48);
    box->setMinimumWidth(0);
    box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    box->setMinimumContentsLength(8);
    box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QFont font = box->font();
    font.setPixelSize(16);
    box->setFont(font);
}
} // namespace
#endif

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent)
{
    /* 无宏时桌面并排：左总线、右伺服+规划页；触控宏打开后改为顶部分页、伺服按钮吸底。 */
    setWindowTitle(QStringLiteral("CiA402 伺服调试（IgH）"));
    m_cmd.mode = LC402_MODE_CSP;
    m_cmd.profile_velocity = 5000;
    m_cmd.planner_vmax = 5000;
    m_cmd.planner_amax = 20000;
    m_cmd.planner_jmax = 200000;
    m_cmd.hw_vmax = 5000;
    m_cmd.hw_amax = 20000;
    m_cmd.hw_gear = 1;
    m_cmd.hw_pulses_per_rev = 100000;
    m_cmd.positive_torque_limit = 5000;
    m_cmd.negative_torque_limit = 5000;
    m_cmd.pp_change_immediately = 1;
    m_cmd.goal = CIA402_GOAL_SWITCH_ON_DISABLED;

    auto *central = new QWidget(this);
    auto *root = new QVBoxLayout(central);
    auto *top = new QHBoxLayout();

    auto *configBox = new QGroupBox(QStringLiteral("总线 / PDO"), central);
    auto *configLayout = new QVBoxLayout(configBox);
    auto *scanRow = new QHBoxLayout();
    m_scanBtn = new QPushButton(QStringLiteral("扫描总线"), configBox);
    scanRow->addWidget(m_scanBtn);
    scanRow->addStretch(1);
    configLayout->addLayout(scanRow);
    m_identity = new QLabel(QStringLiteral("还没有扫描。设备身份和 PDO 组从电机读取，不读 ESI。"), configBox);
    m_identity->setWordWrap(true);
    configLayout->addWidget(m_identity);

    auto *form = new QFormLayout();
    m_slave = new QComboBox(configBox);
    m_periodUs = new QSpinBox(configBox);
    m_periodUs->setRange(250, 4000);
    m_periodUs->setValue(1000);
    m_periodUs->setSuffix(QStringLiteral(" µs"));
    m_dc = new QCheckBox(QStringLiteral("分布时钟 SYNC0"), configBox);
    m_dc->setChecked(true);
    m_assign = new QSpinBox(configBox);
    m_assign->setDisplayIntegerBase(16);
    m_assign->setPrefix(QStringLiteral("0x"));
    m_assign->setRange(0, 65535);
    m_assign->setValue(0x0300);
    m_shift = new QSpinBox(configBox);
    m_shift->setRange(0, 4000000);
    m_shift->setSuffix(QStringLiteral(" ns"));
    form->addRow(QStringLiteral("从站"), m_slave);
    form->addRow(QStringLiteral("周期"), m_periodUs);
    form->addRow(QStringLiteral("分布时钟"), m_dc);
    form->addRow(QStringLiteral("AssignActivate"), m_assign);
    form->addRow(QStringLiteral("SYNC0 偏移"), m_shift);
    configLayout->addLayout(form);

    auto *pdoForm = new QFormLayout();
    m_rxPdo = new QComboBox(configBox);
    m_txPdo = new QComboBox(configBox);
    pdoForm->addRow(QStringLiteral("RxPDO 组"), m_rxPdo);
    pdoForm->addRow(QStringLiteral("TxPDO 组"), m_txPdo);
    configLayout->addLayout(pdoForm);

    m_table = new QTableWidget(0, 5, configBox);
    m_table->setHorizontalHeaderLabels({QStringLiteral("方向"), QStringLiteral("索引"), QStringLiteral("位宽"),
                                        QStringLiteral("CiA402 对象"), QStringLiteral("本模式")});
    m_table->horizontalHeader()->setStretchLastSection(true);
    m_table->verticalHeader()->setVisible(false);
    m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_table->setSelectionMode(QAbstractItemView::NoSelection);
    m_table->setMinimumHeight(220);
    configLayout->addWidget(m_table, 1);
    m_hint = new QLabel(configBox);
    m_hint->setWordWrap(true);
    configLayout->addWidget(m_hint);
    auto *startRow = new QHBoxLayout();
    m_start = new QPushButton(QStringLiteral("启动周期"), configBox);
    m_stop = new QPushButton(QStringLiteral("停止周期"), configBox);
    m_stop->setEnabled(false);
    startRow->addWidget(m_start);
    startRow->addWidget(m_stop);
    configLayout->addLayout(startRow);

    auto *driveBox = new QGroupBox(QStringLiteral("CiA402"), central);
    auto *driveLayout = new QVBoxLayout(driveBox);
    m_state = new QLabel(QStringLiteral("周期未运行"), driveBox);
    m_state->setAlignment(Qt::AlignCenter);
    m_state->setMinimumHeight(56);
    m_state->setStyleSheet(QStringLiteral("background:#444;color:white;font-size:22px;border-radius:6px;"));
    driveLayout->addWidget(m_state);
    m_bus = new QLabel(QStringLiteral("周期进程未运行"), driveBox);
    m_words = new QLabel(driveBox);
    m_motion = new QLabel(driveBox);
    m_bus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_words->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_motion->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_bus->setWordWrap(true);
    m_words->setWordWrap(true);
    m_motion->setWordWrap(true);
    driveLayout->addWidget(m_bus);
    driveLayout->addWidget(m_words);
    driveLayout->addWidget(m_motion);

    auto *buttons = new QGridLayout();
    struct GoalButton {
        const char *text;
        uint32_t goal;
        const char *tip;
        QPushButton **slot;
    };
    const GoalButton goals[] = {
        {"断开电压", CIA402_GOAL_SWITCH_ON_DISABLED, "请求回到未使能。控制字 Disable voltage 0x0000。", &m_btnDisable},
        {"准备接通", CIA402_GOAL_READY, "请求准备接通。控制字 Shutdown 0x0006。", &m_btnShutdown},
        {"伺服接通", CIA402_GOAL_SWITCHED_ON, "请求伺服接通。控制字 Switch on 0x0007。", &m_btnSwitchOn},
        {"运行使能", CIA402_GOAL_OPERATION, "请求运行使能。控制字 Enable operation 0x000F。", &m_btnEnable},
        {"快速停止", CIA402_GOAL_QUICK_STOP, "请求快速停止。控制字 Quick stop 0x0002。只在运行使能时有效。", &m_btnQuick},
    };
    for (int i = 0; i < 5; ++i) {
        auto *button = new QPushButton(QString::fromUtf8(goals[i].text), driveBox);
        button->setProperty("goal", goals[i].goal);
        button->setToolTip(QString::fromUtf8(goals[i].tip));
        *goals[i].slot = button;
        connect(button, &QPushButton::clicked, this, &MainWindow::goalClicked);
        buttons->addWidget(button, i / 3, i % 3);
    }
    m_btnFault = new QPushButton(QStringLiteral("故障复位"), driveBox);
    m_btnFault->setToolTip(QStringLiteral("只在故障状态可用。控制字 0x6040 bit7 先置位再清零。"));
    connect(m_btnFault, &QPushButton::clicked, this, &MainWindow::faultReset);
    buttons->addWidget(m_btnFault, 1, 2);
    driveLayout->addLayout(buttons);

    auto *motionForm = new QFormLayout();
    motionForm->setRowWrapPolicy(QFormLayout::WrapLongRows);
    motionForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_mode = new QComboBox(driveBox);
    m_mode->addItem(QStringLiteral("CSP 位置 (8)"), LC402_MODE_CSP);
    m_mode->addItem(QStringLiteral("CSV 速度 (9)"), LC402_MODE_CSV);
    m_mode->addItem(QStringLiteral("CST 转矩 (10)"), LC402_MODE_CST);
    m_mode->addItem(QStringLiteral("PP 轮廓位置 (1)"), LC402_MODE_PP);
    m_mode->setToolTip(QStringLiteral("0x6060 运行模式。CSP=8，CSV=9，CST=10，PP=1。"));
    m_halt = new QPushButton(QStringLiteral("暂停 Halt"), driveBox);
    m_halt->setCheckable(true);
    m_halt->setToolTip(QStringLiteral("只在运行使能时写入控制字 bit8。松开状态再点一次取消。"));
    m_ppImmediate = new QCheckBox(QStringLiteral("新设定点期间置位 bit5"), driveBox);
    m_ppImmediate->setChecked(true);
    m_ppImmediate->setToolTip(QStringLiteral("控制字 0x6040 bit5，只在 PP 的新设定点脉冲里有效。"));
    m_targetPos = new QSpinBox(driveBox);
    m_profileVel = new QSpinBox(driveBox);
    m_targetVel = new QSpinBox(driveBox);
    m_targetTorque = new QSpinBox(driveBox);
    m_limPos = new QSpinBox(driveBox);
    m_limNeg = new QSpinBox(driveBox);
    m_step = new QSpinBox(driveBox);
    m_targetPos->setRange(-2000000000, 2000000000);
    m_profileVel->setRange(0, 2000000000);
    m_profileVel->setValue(5000);
    m_profileVel->setSuffix(QStringLiteral(" 计数/秒"));
    m_targetVel->setRange(-2000000000, 2000000000);
    m_targetVel->setSuffix(QStringLiteral(" 计数/秒"));
    m_targetTorque->setRange(-32768, 32767);
    m_targetTorque->setSuffix(QStringLiteral(" ‰"));
    m_limPos->setRange(0, 65535);
    m_limPos->setValue(5000);
    m_limPos->setSuffix(QStringLiteral(" ‰"));
    m_limNeg->setRange(0, 65535);
    m_limNeg->setValue(5000);
    m_limNeg->setSuffix(QStringLiteral(" ‰"));
    m_step->setRange(1, 1000000);
    m_step->setValue(1000);
    m_step->setSuffix(QStringLiteral(" 计数"));
    m_targetPos->setToolTip(QStringLiteral("0x607A 目标位置。确认后才下发。运行使能后再确认，电机会朝这个值走。"));
    m_profileVel->setToolTip(QStringLiteral("0x6081 轮廓速度，走 SDO。CSP 时主站也按这个速度插补 0x607A。映射里若有 0x607F，会写成略高的最大轮廓速度。"));
    m_targetVel->setToolTip(QStringLiteral("0x60FF 目标速度。只有 CSV 下发。"));
    m_targetTorque->setToolTip(QStringLiteral("0x6071 目标转矩，额定转矩的千分比。只有 CST 下发。"));
    m_limPos->setToolTip(QStringLiteral("0x60E0 正向转矩限制。只有 PDO 映射了才下发。"));
    m_limNeg->setToolTip(QStringLiteral("0x60E1 负向转矩限制。只有 PDO 映射了才下发。"));
    m_posLabel = new QLabel(QStringLiteral("目标位置 0x607A"), driveBox);
    m_profLabel = new QLabel(QStringLiteral("轮廓速度 0x6081"), driveBox);
    m_velLabel = new QLabel(QStringLiteral("目标速度 0x60FF"), driveBox);
    m_trqLabel = new QLabel(QStringLiteral("目标转矩 0x6071"), driveBox);
    m_limPosLabel = new QLabel(QStringLiteral("正向转矩限制 0x60E0"), driveBox);
    m_limNegLabel = new QLabel(QStringLiteral("负向转矩限制 0x60E1"), driveBox);
    m_ppLabel = new QLabel(QStringLiteral("PP 控制字"), driveBox);
    m_stepLabel = new QLabel(QStringLiteral("步进（界面）"), driveBox);
    motionForm->addRow(QStringLiteral("模式 0x6060"), m_mode);
    motionForm->addRow(QStringLiteral(""), m_halt);
    motionForm->addRow(m_posLabel, m_targetPos);
    motionForm->addRow(m_profLabel, m_profileVel);
    motionForm->addRow(m_velLabel, m_targetVel);
    motionForm->addRow(m_trqLabel, m_targetTorque);
    motionForm->addRow(m_limPosLabel, m_limPos);
    motionForm->addRow(m_limNegLabel, m_limNeg);
    motionForm->addRow(m_ppLabel, m_ppImmediate);
    motionForm->addRow(m_stepLabel, m_step);
    driveLayout->addLayout(motionForm);

    m_confirm = new QPushButton(QStringLiteral("确认下发"), driveBox);
    m_confirm->setToolTip(QStringLiteral("把当前模式对应的参数写入指令。改输入框本身不会下发。"));
    m_applied = new QLabel(QStringLiteral("尚未下发参数。"), driveBox);
    m_applied->setWordWrap(true);
    driveLayout->addWidget(m_applied);

    auto *actionRow = new QHBoxLayout();
    m_stepNeg = new QPushButton(QStringLiteral("位置 −"), driveBox);
    m_stepPos = new QPushButton(QStringLiteral("位置 +"), driveBox);
    m_ppGo = new QPushButton(QStringLiteral("PP 触发定位"), driveBox);
    m_stepNeg->setToolTip(QStringLiteral("把已显示的目标位置减一个步长并下发 0x607A。轮廓速度用已确认的 0x6081。"));
    m_stepPos->setToolTip(m_stepNeg->toolTip());
    m_ppGo->setToolTip(QStringLiteral("用已确认的 0x607A 和 0x6081 产生控制字 bit4。输入框里没确认的值不会被用。"));
    actionRow->addWidget(m_stepNeg);
    actionRow->addWidget(m_stepPos);
    actionRow->addWidget(m_ppGo);
    auto *jogRow = new QHBoxLayout();
    m_jogNeg = new QPushButton(QStringLiteral("按住点动 −"), driveBox);
    m_jogPos = new QPushButton(QStringLiteral("按住点动 +"), driveBox);
    m_jogNeg->setToolTip(QStringLiteral("CSP 按已确认的 0x6081 插补 0x607A。CSV 把速度写进 0x60FF。松开即停。"));
    m_jogPos->setToolTip(m_jogNeg->toolTip());
    jogRow->addWidget(m_jogNeg);
    jogRow->addWidget(m_jogPos);
#if !defined(LC402_TOUCH_UI)
    driveLayout->addWidget(m_confirm);
    driveLayout->addLayout(actionRow);
    driveLayout->addLayout(jogRow);
#endif
    m_detail = new QLabel(QStringLiteral("先扫描总线。使能前把联轴器脱开。进入运行使能后，位置模式会先保持实际位置。"), driveBox);
    m_detail->setWordWrap(true);
    driveLayout->addWidget(m_detail);

#if defined(LC402_TOUCH_UI)
    /* 确认/步进/点动从可滚动内容里拿出来，放到伺服页底部固定栏，避免竖屏被裁掉。 */
    delete top;
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);
#else
    auto *driveTabs = new QTabWidget(central);
    m_tabs = driveTabs;
    driveTabs->addTab(driveBox, QStringLiteral("伺服控制"));
    m_plannerTabIndex = driveTabs->addTab(buildPlannerPage(driveTabs), QStringLiteral("位置规划"));
    m_hwTabIndex = driveTabs->addTab(buildHandwheelPage(driveTabs), QStringLiteral("虚拟手轮"));
    connect(driveTabs, &QTabWidget::currentChanged, this, &MainWindow::plannerTabChanged);
    top->addWidget(configBox, 4);
    top->addWidget(driveTabs, 5);
    root->addLayout(top, 1);
#endif

    auto *logBox = new QGroupBox(central);
    auto *logLayout = new QVBoxLayout(logBox);
    m_logView = new QPlainTextEdit(logBox);
    m_logView->setReadOnly(true);
    m_logView->setMaximumBlockCount(2000);
    m_logView->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    m_logView->setMinimumHeight(140);
    logLayout->addWidget(m_logView);
#if defined(LC402_TOUCH_UI)
    auto *tabs = new QTabWidget(central);
    tabs->setDocumentMode(true);
    tabs->tabBar()->setExpanding(true);
    tabs->setStyleSheet(QStringLiteral(
        "QTabBar::tab { min-height: 52px; min-width: 72px; padding: 8px 8px; font-size: 15px; font-weight: bold; }"
        "QTabWidget::pane { border: 0px; }"));

    auto *busScroll = new QScrollArea(tabs);
    busScroll->setWidgetResizable(true);
    busScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    busScroll->setFrameShape(QFrame::NoFrame);
    busScroll->setSizeAdjustPolicy(QAbstractScrollArea::AdjustIgnored);
    busScroll->setMinimumHeight(80);
    busScroll->setWidget(configBox);
    configBox->setMinimumWidth(0);

    auto *footer = new QFrame(central);
    footer->setObjectName(QStringLiteral("touchFooter"));
    footer->setStyleSheet(QStringLiteral(
        "QFrame#touchFooter { background: #e8e8e8; border-top: 1px solid #b0b0b0; }"));
    footer->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
    auto *footerLayout = new QVBoxLayout(footer);
    footerLayout->setContentsMargins(6, 6, 6, 8);
    footerLayout->setSpacing(6);
    footerLayout->addWidget(m_confirm);
    footerLayout->addLayout(actionRow);
    footerLayout->addLayout(jogRow);

    auto *drivePage = new QWidget(tabs);
    auto *drivePageLayout = new QVBoxLayout(drivePage);
    drivePageLayout->setContentsMargins(0, 0, 0, 0);
    drivePageLayout->setSpacing(0);
    auto *driveScroll = new QScrollArea(drivePage);
    driveScroll->setWidgetResizable(true);
    driveScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    driveScroll->setFrameShape(QFrame::NoFrame);
    driveScroll->setSizeAdjustPolicy(QAbstractScrollArea::AdjustIgnored);
    driveScroll->setMinimumHeight(80);
    driveScroll->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    driveScroll->setWidget(driveBox);
    driveBox->setMinimumWidth(0);
    drivePageLayout->addWidget(driveScroll, 1);
    drivePageLayout->addWidget(footer, 0);

    auto *plannerScroll = new QScrollArea(tabs);
    plannerScroll->setWidgetResizable(true);
    plannerScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    plannerScroll->setFrameShape(QFrame::NoFrame);
    plannerScroll->setSizeAdjustPolicy(QAbstractScrollArea::AdjustIgnored);
    plannerScroll->setMinimumHeight(80);
    plannerScroll->setWidget(buildPlannerPage(plannerScroll));

    m_tabs = tabs;
    tabs->addTab(busScroll, QStringLiteral("总线 / PDO"));
    tabs->addTab(drivePage, QStringLiteral("伺服控制"));
    auto *hwScroll = new QScrollArea(tabs);
    hwScroll->setWidgetResizable(true);
    hwScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    hwScroll->setFrameShape(QFrame::NoFrame);
    hwScroll->setSizeAdjustPolicy(QAbstractScrollArea::AdjustIgnored);
    hwScroll->setMinimumHeight(80);
    hwScroll->setWidget(buildHandwheelPage(hwScroll));

    m_plannerTabIndex = tabs->addTab(plannerScroll, QStringLiteral("位置规划"));
    m_hwTabIndex = tabs->addTab(hwScroll, QStringLiteral("虚拟手轮"));
    tabs->addTab(logBox, QStringLiteral("日志"));
    connect(tabs, &QTabWidget::currentChanged, this, &MainWindow::plannerTabChanged);
    root->addWidget(tabs, 1);
#else
    root->addWidget(logBox);
#endif
    setCentralWidget(central);
#if defined(LC402_TOUCH_UI)
    makeTouchButton(m_scanBtn);
    makeTouchButton(m_start);
    makeTouchButton(m_stop);
    makeTouchButton(m_btnDisable);
    makeTouchButton(m_btnShutdown);
    makeTouchButton(m_btnSwitchOn);
    makeTouchButton(m_btnEnable);
    makeTouchButton(m_btnQuick);
    makeTouchButton(m_btnFault);
    makeTouchButton(m_halt, kTouchMinH, 88);
    makeTouchButton(m_confirm, kTouchMinH, 88);
    makeTouchButton(m_stepNeg);
    makeTouchButton(m_stepPos);
    makeTouchButton(m_ppGo, kTouchMinH, 88);
    makeTouchButton(m_jogNeg, kJogMinH, 88);
    makeTouchButton(m_jogPos, kJogMinH, 88);
    makeTouchCombo(m_slave);
    makeTouchCombo(m_rxPdo);
    makeTouchCombo(m_txPdo);
    makeTouchCombo(m_mode);
    makeTouchSpin(m_periodUs);
    makeTouchSpin(m_assign);
    makeTouchSpin(m_shift);
    makeTouchSpin(m_targetPos);
    makeTouchSpin(m_profileVel);
    makeTouchSpin(m_targetVel);
    makeTouchSpin(m_targetTorque);
    makeTouchSpin(m_limPos);
    makeTouchSpin(m_limNeg);
    makeTouchSpin(m_step);
    m_state->setMinimumHeight(64);
    m_state->setStyleSheet(QStringLiteral("background:#444;color:white;font-size:22px;border-radius:8px;padding:6px;"));
    m_state->setWordWrap(true);
    const QList<QLabel *> formLabels = {m_posLabel, m_profLabel, m_velLabel, m_trqLabel,
                                       m_limPosLabel, m_limNegLabel, m_ppLabel, m_stepLabel};
    for (QLabel *lab : formLabels) {
        if (lab) {
            lab->setWordWrap(true);
        }
    }
    m_table->verticalHeader()->setDefaultSectionSize(36);
    m_table->setMinimumHeight(160);
    m_logView->setMinimumHeight(80);
    m_logView->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    if (m_ppImmediate) {
        m_ppImmediate->setMinimumHeight(40);
        QFont f = m_ppImmediate->font();
        f.setPixelSize(16);
        m_ppImmediate->setFont(f);
    }
    if (m_dc) {
        m_dc->setMinimumHeight(40);
        QFont f = m_dc->font();
        f.setPixelSize(16);
        m_dc->setFont(f);
    }
#endif

    m_logPath = QCoreApplication::applicationDirPath() + QStringLiteral("/lc402.log");
    logBox->setTitle(QStringLiteral("日志  %1").arg(m_logPath));
    m_logFile.setFileName(m_logPath);
    if (!m_logFile.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text)) {
        m_detail->setText(QStringLiteral("日志文件打不开：%1").arg(m_logPath));
    }

    connect(m_scanBtn, &QPushButton::clicked, this, &MainWindow::scanBus);
    connect(&m_scan, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this, [this](int code, QProcess::ExitStatus) { scanFinished(code); });
    connect(&m_rt, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this, [this](int code, QProcess::ExitStatus) {
        const QString err = QString::fromUtf8(m_rt.readAllStandardError()).trimmed();
        if (!err.isEmpty()) {
            appendLog(QStringLiteral("RT"), err);
        }
        appendLog(QStringLiteral("GUI"), QStringLiteral("周期进程结束，退出码 %1。").arg(code));
        if (m_stopping) {
            return;
        }
        m_masterActive = false;
        if (m_start) {
            m_start->setEnabled(m_scan.state() == QProcess::NotRunning);
            m_stop->setEnabled(false);
        }
        setCommConfigEnabled(m_scan.state() == QProcess::NotRunning);
        updateMachineButtons();
    });
    connect(m_slave, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { slaveChanged(); });
    connect(m_rxPdo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { pdoSelectionChanged(true); });
    connect(m_txPdo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { pdoSelectionChanged(true); });
    connect(m_start, &QPushButton::clicked, this, &MainWindow::startCycle);
    connect(m_stop, &QPushButton::clicked, this, &MainWindow::stopCycle);
    connect(m_confirm, &QPushButton::clicked, this, &MainWindow::confirmParams);
    connect(m_mode, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        if (m_updating) {
            return;
        }
        updateParamVisibility();
        fillPdoTable();
        updateHint();
        refreshDirty();
        updateMachineButtons();
    });
    connect(m_stepNeg, &QPushButton::clicked, this, [this]() { stepPosition(-1); });
    connect(m_stepPos, &QPushButton::clicked, this, [this]() { stepPosition(1); });
    connect(m_ppGo, &QPushButton::clicked, this, &MainWindow::triggerProfile);
    connect(m_jogNeg, &QPushButton::pressed, this, [this]() { setJog(-1); });
    connect(m_jogPos, &QPushButton::pressed, this, [this]() { setJog(1); });
    connect(m_jogNeg, &QPushButton::released, this, [this]() { setJog(m_jogPos->isDown() ? 1 : 0); });
    connect(m_jogPos, &QPushButton::released, this, [this]() { setJog(m_jogNeg->isDown() ? -1 : 0); });
    connect(m_halt, &QPushButton::toggled, this, [this](bool on) {
        if (m_updating) {
            return;
        }
        if (on && !motionAllowed(0x6040)) {
            m_updating = true;
            m_halt->setChecked(false);
            m_updating = false;
            appendLog(QStringLiteral("GUI"), QStringLiteral("暂停只在运行使能时写入 0x6040 bit8。"));
            return;
        }
        m_cmd.halt = on ? 1 : 0;
        publishCommand();
        appendLog(QStringLiteral("GUI"), on ? QStringLiteral("暂停：控制字 bit8 置位。") : QStringLiteral("取消暂停：控制字 bit8 清零。"));
    });
    const QList<QSpinBox *> spins = {m_targetPos, m_profileVel, m_targetVel, m_targetTorque, m_limPos, m_limNeg, m_step};
    for (QSpinBox *spin : spins) {
        connect(spin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) { refreshDirty(); });
    }
    connect(m_ppImmediate, &QCheckBox::toggled, this, [this](bool) {
        if (!m_updating) {
            refreshDirty();
        }
    });

    updateParamVisibility();
    updateMachineButtons();
    refreshDirty();
    appendLog(QStringLiteral("GUI"), QStringLiteral("界面启动。PDO 从电机读取，参数要按确认下发。"));
    openIghLog();
    if (ensureShm()) {
        const uint32_t pid = __atomic_load_n(&m_shm->rt_pid, __ATOMIC_ACQUIRE);
        if (lc402_rt_is_running(pid)) {
            appendLog(QStringLiteral("GUI"),
                      QStringLiteral("周期进程 pid %1 已在运行。点停止周期会先下发断开电压，再释放主站。").arg(pid));
            m_commandAdopted = adoptCommand();
            m_start->setEnabled(false);
            m_stop->setEnabled(true);
            setCommConfigEnabled(false);
        }
    }

    m_timer = new QTimer(this);
    connect(m_timer, &QTimer::timeout, this, &MainWindow::poll);
    m_timer->start(50);
}

MainWindow::~MainWindow()
{
    if (m_scan.state() != QProcess::NotRunning) {
        m_scan.kill();
        m_scan.waitForFinished(1000);
    }
    stopCycle();
}

uint32_t MainWindow::monotonicMs() const
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint32_t>(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u);
}

/* 创建或接入 /lc402_igh_lc10e。magic 不匹配则清零，避免和旧布局混用。 */
bool MainWindow::ensureShm()
{
    if (m_shm) {
        return true;
    }
    int fd = shm_open(LC402_SHM_NAME, O_CREAT | O_RDWR, 0666);
    if (fd < 0) {
        return false;
    }
    if (ftruncate(fd, sizeof(lc402_shm_t)) != 0) {
        ::close(fd);
        return false;
    }
    void *mem = mmap(nullptr, sizeof(lc402_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED) {
        return false;
    }
    m_shm = static_cast<lc402_shm_t *>(mem);
    if (m_shm->magic != LC402_SHM_MAGIC) {
        std::memset(m_shm, 0, sizeof(*m_shm));
        __atomic_store_n(&m_shm->magic, LC402_SHM_MAGIC, __ATOMIC_RELEASE);
    } else {
        const uint32_t pid = __atomic_load_n(&m_shm->rt_pid, __ATOMIC_ACQUIRE);
        if (pid != 0 && !lc402_rt_is_running(pid)) {
            uint32_t expected = pid;
            __atomic_compare_exchange_n(&m_shm->rt_pid, &expected, 0u, false, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE);
        }
    }
    return true;
}

void MainWindow::appendLog(const QString &source, const QString &text)
{
    const QString line = QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss.zzz"))
        + QStringLiteral(" [") + source + QStringLiteral("] ") + text.trimmed();
    if (m_logView) {
        m_logView->appendPlainText(line);
    }
    if (m_logFile.isOpen()) {
        m_logFile.write(line.toUtf8());
        m_logFile.write("\n");
        m_logFile.flush();
    }
}

void MainWindow::drainRtLog()
{
    if (!m_shm) {
        return;
    }
    const uint32_t seq = __atomic_load_n(&m_shm->log.write_seq, __ATOMIC_ACQUIRE);
    if (seq == m_seenLog) {
        return;
    }
    if (seq < m_seenLog) {
        m_seenLog = 0;
    }
    uint32_t start = m_seenLog + 1;
    if (seq >= start && seq - start >= LC402_LOG_CAP) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("实时日志环被盖掉一段。"));
        start = seq - LC402_LOG_CAP + 1;
    }
    for (uint32_t i = start; i <= seq; ++i) {
        lc402_log_line_t line;
        std::memcpy(&line, &m_shm->log.line[(i - 1u) % LC402_LOG_CAP], sizeof line);
        if (line.seq != i || line.text[0] == '\0') {
            continue;
        }
        appendLog(QStringLiteral("RT"), QString::fromUtf8(line.text));
    }
    m_seenLog = seq;
}

void MainWindow::openIghLog()
{
    const QStringList paths = {QStringLiteral("/var/log/kern.log"), QStringLiteral("/var/log/syslog")};
    for (const QString &path : paths) {
        m_ighFile.setFileName(path);
        if (!m_ighFile.open(QIODevice::ReadOnly)) {
            continue;
        }
        const qint64 size = m_ighFile.size();
        const qint64 start = size > 262144 ? size - 262144 : 0;
        m_ighFile.seek(start);
        if (start > 0) {
            m_ighFile.readLine();
        }
        QStringList kept;
        while (!m_ighFile.atEnd()) {
            const QString line = QString::fromUtf8(m_ighFile.readLine()).trimmed();
            if (isIghLine(line)) {
                kept << line;
                if (kept.size() > 40) {
                    kept.removeFirst();
                }
            }
        }
        for (const QString &line : kept) {
            appendLog(QStringLiteral("IGH"), line);
        }
        m_ighPos = m_ighFile.pos();
        appendLog(QStringLiteral("GUI"), QStringLiteral("IgH 内核日志接在 %1，只收 EtherCAT / ec_master。").arg(path));
        return;
    }
    appendLog(QStringLiteral("GUI"), QStringLiteral("读不到 /var/log/kern.log 和 /var/log/syslog，IgH 内核日志进不了本软件。"));
}

void MainWindow::pollIgh()
{
    if (!m_ighFile.isOpen()) {
        return;
    }
    const qint64 size = m_ighFile.size();
    if (size < m_ighPos) {
        m_ighFile.seek(0);
        m_ighPos = 0;
    }
    if (size == m_ighPos) {
        return;
    }
    m_ighFile.seek(m_ighPos);
    while (!m_ighFile.atEnd()) {
        const QString line = QString::fromUtf8(m_ighFile.readLine()).trimmed();
        if (isIghLine(line)) {
            appendLog(QStringLiteral("IGH"), line);
        }
    }
    m_ighPos = m_ighFile.pos();
}

uint32_t MainWindow::effectiveMap() const
{
    if (m_shm && m_rt.state() != QProcess::NotRunning) {
        lc402_status_t status;
        if (lc402_seq_load(&m_shm->status, &status, sizeof status) && status.master_active && status.pdo_map != 0) {
            return status.pdo_map;
        }
    }
    uint32_t map = 0;
    if (const LcMapGroup *rx = selectedGroup(true)) {
        for (const LcMapEntry &entry : rx->entries) {
            map |= lc402_map_bit(entry.index);
        }
    }
    if (const LcMapGroup *tx = selectedGroup(false)) {
        for (const LcMapEntry &entry : tx->entries) {
            map |= lc402_map_bit(entry.index);
        }
    }
    return map;
}

int MainWindow::selectedSlaveIndex() const
{
    if (!m_slave) {
        return -1;
    }
    const int position = m_slave->currentData().toInt();
    for (int i = 0; i < m_slaves.size(); ++i) {
        if (m_slaves.at(i).position == position) {
            return i;
        }
    }
    return -1;
}

const LcMapGroup *MainWindow::selectedGroup(bool rx) const
{
    const QComboBox *box = rx ? m_rxPdo : m_txPdo;
    const QVector<LcMapGroup> &groups = rx ? m_rxGroups : m_txGroups;
    if (!box) {
        return nullptr;
    }
    const int index = box->currentData().toInt();
    if (index < 0 || index >= groups.size()) {
        return nullptr;
    }
    return &groups.at(index);
}

QString MainWindow::applyDraft(bool commit)
{
    const int mode = m_mode->currentData().toInt();
    const uint32_t map = effectiveMap();
    const uint32_t need = lc402_mode_required_map(mode);
    if (!lc402_mode_ok(mode)) {
        return QStringLiteral("模式无效。");
    }
    if (need != 0 && (map & need) != need) {
        return QStringLiteral("当前 PDO 组没有这个模式要下发的对象。换一组 PDO，或换模式。");
    }
    const bool running = m_rt.state() != QProcess::NotRunning;
    if (running && mode != m_cmd.mode && (map & LC402_MAP_MODE) == 0) {
        if (!m_masterActive || m_ciaState != CIA402_SWITCH_ON_DISABLED) {
            return QStringLiteral("先断开电压，回到未使能，再改模式。0x6060 只在未使能时用 SDO 写。");
        }
    }
    if (lc402_mode_needs_dc(mode) && (!m_dc->isChecked() || m_assign->value() == 0)) {
        return QStringLiteral("CSP / CSV / CST 需要分布时钟，AssignActivate 不能为 0。");
    }
    m_cmd.mode = mode;
    m_cmd.pp_change_immediately = (mode == LC402_MODE_PP && m_ppImmediate->isChecked()) ? 1 : 0;
    if (lc402_mode_input(mode, 0x607A)) {
        m_cmd.target_position = m_targetPos->value();
        if (commit) {
            m_cmd.target_seq += 1;
        }
    }
    if (lc402_mode_input(mode, 0x6081)) {
        m_cmd.profile_velocity = m_profileVel->value();
    }
    if (lc402_mode_input(mode, 0x60FF)) {
        m_cmd.target_velocity = m_targetVel->value();
    }
    if (lc402_mode_input(mode, 0x6071)) {
        m_cmd.target_torque = static_cast<int16_t>(m_targetTorque->value());
    }
    if (map & LC402_MAP_TRQ_POS) {
        m_cmd.positive_torque_limit = static_cast<uint16_t>(m_limPos->value());
    }
    if (map & LC402_MAP_TRQ_NEG) {
        m_cmd.negative_torque_limit = static_cast<uint16_t>(m_limNeg->value());
    }
    if (commit) {
        m_cmd.param_seq += 1;
    }
    return {};
}

void MainWindow::publishCommand()
{
    if (!ensureShm()) {
        return;
    }
    m_cmd.heartbeat_ms = monotonicMs();
    lc402_seq_store(&m_shm->command, &m_cmd, sizeof(m_cmd));
}

bool MainWindow::adoptCommand()
{
    if (!m_shm) {
        return false;
    }
    lc402_command_t cmd{};
    if (!lc402_seq_load(&m_shm->command, &cmd, sizeof cmd)) {
        return false;
    }
    m_cmd = cmd;
    lc402_status_t status{};
    if (lc402_seq_load(&m_shm->status, &status, sizeof status)) {
        m_masterActive = status.master_active != 0;
        m_ciaState = status.cia_state;
        m_modeViaSdo = status.mode_via_sdo != 0;
        m_modeDisplay = status.mode_display;
    }
    m_updating = true;
    if (m_plannerPageActive) {
        m_cmd.mode = LC402_MODE_CSP;
        m_cmd.planner_enable = 1;
        m_cmd.hw_enable = 0;
    }
    if (m_hwPageActive) {
        m_cmd.mode = LC402_MODE_CSP;
        m_cmd.hw_enable = 1;
        m_cmd.planner_enable = 0;
    }
    const int modeIndex = m_mode->findData(m_cmd.mode);
    if (modeIndex >= 0) {
        m_mode->setCurrentIndex(modeIndex);
    }
    if (m_mode) {
        m_mode->setEnabled(!m_plannerPageActive && !m_hwPageActive);
    }
    m_targetPos->setValue(m_cmd.target_position);
    m_profileVel->setValue(std::max(0, m_cmd.profile_velocity));
    m_targetVel->setValue(m_cmd.target_velocity);
    m_targetTorque->setValue(m_cmd.target_torque);
    m_limPos->setValue(m_cmd.positive_torque_limit);
    m_limNeg->setValue(m_cmd.negative_torque_limit);
    m_ppImmediate->setChecked(m_cmd.pp_change_immediately != 0);
    m_halt->setChecked(m_cmd.halt != 0);
    m_updating = false;
    rememberAppliedText();
    updateParamVisibility();
    fillPdoTable();
    refreshDirty();
    updateMachineButtons();
    return true;
}

QString MainWindow::appliedSummary() const
{
    QStringList parts;
    parts << modeName(m_cmd.mode);
    if (lc402_mode_setpoint(m_cmd.mode, 0x607A)) {
        parts << QStringLiteral("0x607A=%1").arg(m_cmd.target_position);
    }
    if (lc402_mode_setpoint(m_cmd.mode, 0x6081)) {
        parts << QStringLiteral("0x6081=%1").arg(m_cmd.profile_velocity);
    }
    if (lc402_mode_setpoint(m_cmd.mode, 0x60FF)) {
        parts << QStringLiteral("0x60FF=%1").arg(m_cmd.target_velocity);
    }
    if (lc402_mode_setpoint(m_cmd.mode, 0x6071)) {
        parts << QStringLiteral("0x6071=%1").arg(m_cmd.target_torque);
    }
    if (m_cmd.positive_torque_limit != 0 && (m_limPos && m_limPos->isVisible())) {
        parts << QStringLiteral("0x60E0=%1").arg(m_cmd.positive_torque_limit);
    }
    if (m_cmd.negative_torque_limit != 0 && (m_limNeg && m_limNeg->isVisible())) {
        parts << QStringLiteral("0x60E1=%1").arg(m_cmd.negative_torque_limit);
    }
    if (m_cmd.mode == LC402_MODE_PP) {
        parts << (m_cmd.pp_change_immediately ? QStringLiteral("bit5 开") : QStringLiteral("bit5 关"));
    }
    return parts.join(QStringLiteral("  "));
}

void MainWindow::rememberAppliedText()
{
    m_applied->setText(QStringLiteral("已下发  %1").arg(appliedSummary()));
}

void MainWindow::refreshDirty()
{
    if (!m_confirm || !m_mode) {
        return;
    }
    const int mode = m_mode->currentData().toInt();
    bool dirty = mode != m_cmd.mode;
    if (lc402_mode_input(mode, 0x607A) && m_targetPos->value() != m_cmd.target_position) {
        dirty = true;
    }
    if (lc402_mode_input(mode, 0x6081) && m_profileVel->value() != m_cmd.profile_velocity) {
        dirty = true;
    }
    if (lc402_mode_input(mode, 0x60FF) && m_targetVel->value() != m_cmd.target_velocity) {
        dirty = true;
    }
    if (lc402_mode_input(mode, 0x6071) && m_targetTorque->value() != m_cmd.target_torque) {
        dirty = true;
    }
    if (m_limPos->isVisible() && m_limPos->value() != m_cmd.positive_torque_limit) {
        dirty = true;
    }
    if (m_limNeg->isVisible() && m_limNeg->value() != m_cmd.negative_torque_limit) {
        dirty = true;
    }
    if (mode == LC402_MODE_PP && ((m_ppImmediate->isChecked() ? 1 : 0) != m_cmd.pp_change_immediately)) {
        dirty = true;
    }
    m_confirm->setText(dirty ? QStringLiteral("确认下发*") : QStringLiteral("确认下发"));
}

void MainWindow::updateParamVisibility()
{
    const int mode = m_mode ? m_mode->currentData().toInt() : LC402_MODE_CSP;
    const uint32_t map = effectiveMap();
    setRow(m_posLabel, m_targetPos, lc402_mode_input(mode, 0x607A), (map & LC402_MAP_POS_TARGET) != 0);
    setRow(m_profLabel, m_profileVel, lc402_mode_input(mode, 0x6081), true);
    setRow(m_velLabel, m_targetVel, lc402_mode_input(mode, 0x60FF), (map & LC402_MAP_VEL_TARGET) != 0);
    setRow(m_trqLabel, m_targetTorque, lc402_mode_input(mode, 0x6071), (map & LC402_MAP_TRQ_TARGET) != 0);
    setRow(m_limPosLabel, m_limPos, (map & LC402_MAP_TRQ_POS) != 0, true);
    setRow(m_limNegLabel, m_limNeg, (map & LC402_MAP_TRQ_NEG) != 0, true);
    setRow(m_ppLabel, m_ppImmediate, mode == LC402_MODE_PP, true);
    const bool step = mode == LC402_MODE_PP || mode == LC402_MODE_CSP;
    setRow(m_stepLabel, m_step, step, true);
    if (m_stepNeg) {
        m_stepNeg->setVisible(step);
    }
    if (m_stepPos) {
        m_stepPos->setVisible(step);
    }
    if (m_ppGo) {
        m_ppGo->setVisible(mode == LC402_MODE_PP);
    }
    const bool jog = mode == LC402_MODE_CSP || mode == LC402_MODE_CSV;
    if (m_jogNeg) {
        m_jogNeg->setVisible(jog);
    }
    if (m_jogPos) {
        m_jogPos->setVisible(jog);
    }
}

void MainWindow::updateHint()
{
    if (!m_hint) {
        return;
    }
    const int mode = m_mode->currentData().toInt();
    const uint32_t map = effectiveMap();
    const uint32_t need = lc402_mode_required_map(mode);
    QStringList notes;
    if (!m_haveGroups) {
        notes << QStringLiteral("点「扫描总线」，从电机读取 PDO 配置组。");
    }
    if (m_haveGroups && (map & need) != need) {
        notes << QStringLiteral("这组 PDO 缺当前模式要下发的对象，确认下发会被拒绝。");
    }
    if (m_haveGroups && (map & LC402_MAP_MODE) == 0) {
        notes << QStringLiteral("映射里没有 0x6060。启动时在 PREOP 写一次。运行中要改模式，先断开电压回到未使能再确认。主站用 SDO 写 0x6060，读回 0x6061 一致后才允许再使能。");
    }
    const LcMapGroup *rx = selectedGroup(true);
    const LcMapGroup *tx = selectedGroup(false);
    const bool rxFixed = rx && rx->index >= 0x1700 && rx->index <= 0x17FF;
    const bool txFixed = tx && tx->index >= 0x1B00 && tx->index <= 0x1BFF;
    if (rxFixed || txFixed) {
        notes << QStringLiteral("固定组只读。启动时从站先停在 PREOP，条目写入 0x1600/0x1A00，再改 0x1C12/0x1C13，然后才进 OP。");
    }
    if (rx && !rxFixed && m_assignedRx != 0 && rx->index != m_assignedRx) {
        notes << QStringLiteral("选中的 RxPDO 不是电机当前分配。启动后主站在 PREOP 改写 0x1C12。");
    }
    if (tx && !txFixed && m_assignedTx != 0 && tx->index != m_assignedTx) {
        notes << QStringLiteral("选中的 TxPDO 不是电机当前分配。启动后主站在 PREOP 改写 0x1C13。");
    }
    if (lc402_mode_needs_dc(mode)) {
        notes << QStringLiteral("这个模式需要分布时钟。AssignActivate 默认 0x0300（SYNC0）。");
    }
    if (mode == LC402_MODE_CSP || mode == LC402_MODE_PP) {
        notes << QStringLiteral("进入运行使能后先保持实际位置。再点确认下发，才会按 0x607A 走。");
    }
    m_hint->setText(notes.join(QStringLiteral(" ")));
}

void MainWindow::fillPdoTable()
{
    const LcMapGroup *rx = selectedGroup(true);
    const LcMapGroup *tx = selectedGroup(false);
    const int mode = m_mode->currentData().toInt();
    const int rxCount = rx ? rx->entries.size() : 0;
    const int txCount = tx ? tx->entries.size() : 0;
    m_table->setRowCount(rxCount + txCount);
    auto writeRow = [this, mode](int row, bool isRx, const LcMapEntry &entry) {
        const QString name = entry.index == 0
            ? QStringLiteral("填充")
            : (entry.name.isEmpty() ? QStringLiteral("0x%1").arg(entry.index, 4, 16, QLatin1Char('0')) : entry.name);
        m_table->setItem(row, 0, new QTableWidgetItem(isRx ? QStringLiteral("Rx") : QStringLiteral("Tx")));
        m_table->setItem(row, 1, new QTableWidgetItem(QStringLiteral("%1:%2")
                                                          .arg(entry.index, 4, 16, QLatin1Char('0'))
                                                          .arg(entry.sub)));
        m_table->setItem(row, 2, new QTableWidgetItem(QString::number(entry.bits)));
        m_table->setItem(row, 3, new QTableWidgetItem(name));
        m_table->setItem(row, 4, new QTableWidgetItem(accessText(isRx, entry.index, mode)));
    };
    for (int i = 0; i < rxCount; ++i) {
        writeRow(i, true, rx->entries.at(i));
    }
    for (int i = 0; i < txCount; ++i) {
        writeRow(rxCount + i, false, tx->entries.at(i));
    }
}

void MainWindow::updateMachineButtons()
{
    const bool on = m_masterActive;
    const auto state = static_cast<cia402_state_t>(m_ciaState);
    const uint32_t map = effectiveMap();
    const bool op = on && state == CIA402_OPERATION_ENABLED;
    auto enable = [](QPushButton *button, bool enabled) {
        if (button) {
            button->setEnabled(enabled);
        }
    };
    const bool modeReady = !m_modeViaSdo || (m_modeDisplay != 0 && m_modeDisplay == m_cmd.mode);
    enable(m_btnDisable, on && (state == CIA402_READY_TO_SWITCH_ON || state == CIA402_SWITCHED_ON
                                || state == CIA402_OPERATION_ENABLED || state == CIA402_QUICK_STOP_ACTIVE));
    enable(m_btnShutdown, on && modeReady && (state == CIA402_SWITCH_ON_DISABLED || state == CIA402_SWITCHED_ON
                                              || state == CIA402_OPERATION_ENABLED));
    enable(m_btnSwitchOn, on && modeReady && (state == CIA402_READY_TO_SWITCH_ON || state == CIA402_OPERATION_ENABLED));
    enable(m_btnEnable, on && modeReady && (state == CIA402_SWITCHED_ON || state == CIA402_QUICK_STOP_ACTIVE));
    enable(m_btnQuick, on && state == CIA402_OPERATION_ENABLED);
    enable(m_btnFault, on && state == CIA402_FAULT);

    const bool posMove = op && (m_cmd.mode == LC402_MODE_PP || m_cmd.mode == LC402_MODE_CSP)
        && (map & LC402_MAP_POS_TARGET) != 0;
    const bool velMove = op && m_cmd.mode == LC402_MODE_CSV && (map & LC402_MAP_VEL_TARGET) != 0;
    enable(m_stepNeg, posMove);
    enable(m_stepPos, posMove);
    enable(m_jogNeg, posMove || velMove);
    enable(m_jogPos, posMove || velMove);
    enable(m_ppGo, op && m_cmd.mode == LC402_MODE_PP && (map & LC402_MAP_POS_TARGET) != 0);
    enable(m_plannerGo, op && m_cmd.mode == LC402_MODE_CSP && (map & LC402_MAP_POS_TARGET) != 0);
    enable(m_plannerStop, on);
    enable(m_halt, op);
    if (!op && m_halt && m_halt->isChecked()) {
        m_updating = true;
        m_halt->setChecked(false);
        m_updating = false;
        if (m_cmd.halt) {
            m_cmd.halt = 0;
            publishCommand();
        }
    }
}

bool MainWindow::motionAllowed(uint16_t object) const
{
    if (!m_masterActive || m_ciaState != CIA402_OPERATION_ENABLED) {
        return false;
    }
    const uint32_t bit = lc402_map_bit(object);
    if (bit == 0) {
        return true;
    }
    return (effectiveMap() & bit) != 0;
}

void MainWindow::setCommConfigEnabled(bool enabled)
{
    const QList<QWidget *> widgets = {m_slave, m_rxPdo, m_txPdo, m_periodUs, m_dc, m_assign, m_shift, m_scanBtn};
    for (QWidget *widget : widgets) {
        if (widget) {
            widget->setEnabled(enabled);
        }
    }
    if (m_start) {
        m_start->setEnabled(enabled && m_scan.state() == QProcess::NotRunning);
    }
}

void MainWindow::scanBus()
{
    if (m_stopping) {
        return;
    }
    if (m_rt.state() != QProcess::NotRunning) {
        QMessageBox::warning(this, QStringLiteral("扫描"), QStringLiteral("先停止周期，再读电机上的 PDO。"));
        return;
    }
    if (ensureShm()) {
        const uint32_t pid = __atomic_load_n(&m_shm->rt_pid, __ATOMIC_ACQUIRE);
        if (lc402_rt_is_running(pid)) {
            QMessageBox::warning(this, QStringLiteral("扫描"),
                                 QStringLiteral("周期进程 pid %1 还占着主站。先停止周期。").arg(pid));
            m_stop->setEnabled(true);
            return;
        }
    }
    if (m_scan.state() != QProcess::NotRunning) {
        return;
    }
    if (!ensureShm()) {
        QMessageBox::warning(this, QStringLiteral("共享内存"), QStringLiteral("创建共享内存失败。"));
        return;
    }
    int position = 0;
    if (m_slave->count() > 0 && m_slave->currentIndex() >= 0) {
        position = m_slave->currentData().toInt();
    }
    const QString program = QCoreApplication::applicationDirPath() + QStringLiteral("/lc402_rt");
    appendLog(QStringLiteral("GUI"), QStringLiteral("扫描总线，向站 %1 读取 PDO 配置组。").arg(position));
    m_detail->setText(QStringLiteral("正在从电机读取 PDO，邮箱往返需要几秒。"));
    setCommConfigEnabled(false);
    m_scan.start(program, {QStringLiteral("--scan"), QString::number(position)});
    if (!m_scan.waitForStarted(2000)) {
        setCommConfigEnabled(true);
        appendLog(QStringLiteral("GUI"), QStringLiteral("扫描进程启动失败：%1").arg(program));
        QMessageBox::warning(this, QStringLiteral("扫描"), QStringLiteral("启动失败：%1").arg(program));
    }
}

void MainWindow::scanFinished(int code)
{
    const QString err = QString::fromUtf8(m_scan.readAllStandardError()).trimmed();
    if (!err.isEmpty()) {
        appendLog(QStringLiteral("RT"), err);
    }
    bool loaded = false;
    if (m_shm) {
        auto scan = std::make_unique<lc402_scan_t>();
        std::memset(scan.get(), 0, sizeof(lc402_scan_t));
        if (lc402_seq_load(&m_shm->scan, scan.get(), sizeof(lc402_scan_t)) && scan->magic == LC402_SHM_MAGIC) {
            if (scan->error == 0) {
                applyScan(*scan);
                loaded = true;
                appendLog(QStringLiteral("GUI"), QString::fromUtf8(scan->detail));
            } else {
                m_detail->setText(QString::fromUtf8(scan->detail));
                appendLog(QStringLiteral("GUI"), QString::fromUtf8(scan->detail));
            }
        } else {
            appendLog(QStringLiteral("GUI"), QStringLiteral("没有读到扫描结果。"));
        }
    }
    if (!loaded && m_haveGroups) {
        m_updating = true;
        for (int i = 0; i < m_slave->count(); ++i) {
            if (m_slave->itemData(i).toInt() == m_loadedPosition) {
                m_slave->setCurrentIndex(i);
                break;
            }
        }
        m_updating = false;
    }
    if (code != 0 && !loaded) {
        m_detail->setText(QStringLiteral("扫描失败，退出码 %1。").arg(code));
    }
    drainRtLog();
    setCommConfigEnabled(m_rt.state() == QProcess::NotRunning);
    updateParamVisibility();
    updateHint();
    refreshDirty();
}

void MainWindow::applyScan(const lc402_scan_t &scan)
{
    m_updating = true;
    m_slaves.clear();
    m_slave->clear();
    for (int i = 0; i < scan.slave_count && i < LC402_MAX_SLAVES; ++i) {
        const lc402_slave_brief_t &src = scan.slaves[i];
        if (!src.present) {
            continue;
        }
        LcSlave slave;
        slave.position = src.position;
        slave.vendor = src.vendor_id;
        slave.product = src.product_code;
        slave.revision = src.revision;
        slave.serial = src.serial;
        slave.al = src.al_state;
        slave.name = QString::fromUtf8(src.name);
        m_slaves.push_back(slave);
        m_slave->addItem(QStringLiteral("%1  %2  0x%3:0x%4")
                             .arg(slave.position)
                             .arg(slave.name)
                             .arg(slave.vendor, 8, 16, QLatin1Char('0'))
                             .arg(slave.product, 8, 16, QLatin1Char('0')),
                         slave.position);
    }
    int slaveSelect = 0;
    for (int i = 0; i < m_slave->count(); ++i) {
        if (m_slave->itemData(i).toUInt() == scan.selected) {
            slaveSelect = i;
            break;
        }
    }
    if (m_slave->count() > 0) {
        m_slave->setCurrentIndex(slaveSelect);
    }

    m_rxGroups.clear();
    m_txGroups.clear();
    m_rxPdo->clear();
    m_txPdo->clear();
    for (int i = 0; i < scan.n_rx && i < LC402_MAX_GROUPS; ++i) {
        const lc402_pdo_group_t &src = scan.rx[i];
        LcMapGroup group;
        group.index = src.index;
        group.assigned = src.assigned != 0;
        for (int e = 0; e < src.n_entries && e < LC402_MAX_ENTRIES; ++e) {
            LcMapEntry entry;
            entry.index = src.entries[e].index;
            entry.sub = src.entries[e].subindex;
            entry.bits = src.entries[e].bit_len;
            entry.name = QString::fromUtf8(src.entries[e].name);
            group.entries.push_back(entry);
        }
        m_rxGroups.push_back(group);
        m_rxPdo->addItem(groupLabel(group), m_rxGroups.size() - 1);
    }
    for (int i = 0; i < scan.n_tx && i < LC402_MAX_GROUPS; ++i) {
        const lc402_pdo_group_t &src = scan.tx[i];
        LcMapGroup group;
        group.index = src.index;
        group.assigned = src.assigned != 0;
        for (int e = 0; e < src.n_entries && e < LC402_MAX_ENTRIES; ++e) {
            LcMapEntry entry;
            entry.index = src.entries[e].index;
            entry.sub = src.entries[e].subindex;
            entry.bits = src.entries[e].bit_len;
            entry.name = QString::fromUtf8(src.entries[e].name);
            group.entries.push_back(entry);
        }
        m_txGroups.push_back(group);
        m_txPdo->addItem(groupLabel(group), m_txGroups.size() - 1);
    }
    m_assignedRx = scan.assigned_rx;
    m_assignedTx = scan.assigned_tx;
    if (m_rxPdo->count() > 0) {
        m_rxPdo->setCurrentIndex(preferGroup(m_rxGroups, m_assignedRx));
    }
    if (m_txPdo->count() > 0) {
        m_txPdo->setCurrentIndex(preferGroup(m_txGroups, m_assignedTx));
    }
    m_haveGroups = scan.n_rx > 0 || scan.n_tx > 0;
    m_loadedPosition = scan.selected;
    m_updating = false;

    const int slaveIndex = selectedSlaveIndex();
    if (slaveIndex >= 0) {
        const LcSlave &slave = m_slaves.at(slaveIndex);
        m_identity->setText(QStringLiteral("站 %1  %2\n厂商 0x%3    产品 0x%4    修订 0x%5    序列 %6    AL 0x%7")
                                .arg(slave.position)
                                .arg(slave.name)
                                .arg(slave.vendor, 8, 16, QLatin1Char('0'))
                                .arg(slave.product, 8, 16, QLatin1Char('0'))
                                .arg(slave.revision, 8, 16, QLatin1Char('0'))
                                .arg(slave.serial)
                                .arg(slave.al, 2, 16, QLatin1Char('0')));
    } else {
        m_identity->setText(QString::fromUtf8(scan.detail));
    }
    m_detail->setText(QString::fromUtf8(scan.detail));
    pdoSelectionChanged(false);
}

void MainWindow::slaveChanged()
{
    if (m_updating) {
        return;
    }
    if (m_rt.state() != QProcess::NotRunning || m_scan.state() != QProcess::NotRunning) {
        return;
    }
    if (m_slave->currentIndex() < 0) {
        return;
    }
    const auto position = static_cast<uint16_t>(m_slave->currentData().toUInt());
    if (m_haveGroups && position == m_loadedPosition) {
        return;
    }
    scanBus();
}

void MainWindow::pdoSelectionChanged(bool fromUser)
{
    if (m_updating) {
        return;
    }
    fillPdoTable();
    updateParamVisibility();
    updateHint();
    refreshDirty();
    updateMachineButtons();
    if (fromUser) {
        const LcMapGroup *rx = selectedGroup(true);
        const LcMapGroup *tx = selectedGroup(false);
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("选择 PDO 组 Rx 0x%1，Tx 0x%2。")
                      .arg(rx ? rx->index : 0, 4, 16, QLatin1Char('0'))
                      .arg(tx ? tx->index : 0, 4, 16, QLatin1Char('0')));
    }
}

void MainWindow::confirmParams()
{
    const QString error = applyDraft(true);
    if (!error.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("参数"), error);
        appendLog(QStringLiteral("GUI"), QStringLiteral("确认被拒绝：%1").arg(error));
        return;
    }
    publishCommand();
    rememberAppliedText();
    refreshDirty();
    appendLog(QStringLiteral("GUI"), QStringLiteral("确认下发 %1").arg(appliedSummary()));
    if ((m_cmd.mode == LC402_MODE_CSP || m_cmd.mode == LC402_MODE_PP)
        && m_ciaState != CIA402_OPERATION_ENABLED) {
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("位置参数已记录。进入运行使能后先保持实际位置，需要再确认一次才跟踪 0x607A。"));
    }
}

void MainWindow::goalClicked()
{
    auto *button = qobject_cast<QPushButton *>(sender());
    if (!button) {
        return;
    }
    const uint32_t goal = button->property("goal").toUInt();
    m_cmd.goal = goal;
    m_cmd.goal_seq += 1;
    publishCommand();
    appendLog(QStringLiteral("GUI"),
              QStringLiteral("请求「%1」，对应 %2。状态机按当前状态只走这一拍。")
                  .arg(QString::fromUtf8(cia402_goal_name(static_cast<cia402_goal_t>(goal))))
                  .arg(goalCommand(goal)));
}

void MainWindow::faultReset()
{
    if (m_ciaState != CIA402_FAULT) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("故障复位只在故障状态发送。"));
        return;
    }
    m_cmd.fault_reset_seq += 1;
    publishCommand();
    appendLog(QStringLiteral("GUI"), QStringLiteral("请求故障复位，控制字 0x6040 bit7。"));
}

void MainWindow::stepPosition(int direction)
{
    if (!motionAllowed(0x607A) || (m_cmd.mode != LC402_MODE_CSP && m_cmd.mode != LC402_MODE_PP)) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("位置步进需要运行使能，并且当前模式和 PDO 都用 0x607A。"));
        return;
    }
    const qint64 span = static_cast<qint64>(m_cmd.target_position)
        + static_cast<qint64>(direction) * static_cast<qint64>(m_step->value());
    int next = m_cmd.target_position;
    if (span > m_targetPos->maximum()) {
        next = m_targetPos->maximum();
    } else if (span < m_targetPos->minimum()) {
        next = m_targetPos->minimum();
    } else {
        next = static_cast<int>(span);
    }
    m_targetPos->setValue(next);
    m_cmd.target_position = next;
    m_cmd.target_seq += 1;
    m_cmd.param_seq += 1;
    if (m_cmd.mode == LC402_MODE_PP) {
        m_cmd.pp_trigger_seq += 1;
    }
    publishCommand();
    rememberAppliedText();
    refreshDirty();
    appendLog(QStringLiteral("GUI"),
              QStringLiteral("位置步进 %1，0x607A=%2，使用已确认的 0x6081=%3。")
                  .arg(direction * m_step->value())
                  .arg(next)
                  .arg(m_cmd.profile_velocity));
}

void MainWindow::triggerProfile()
{
    if (m_cmd.mode != LC402_MODE_PP || !motionAllowed(0x607A)) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("PP 触发需要运行使能、模式为 PP，并且 PDO 有 0x607A。"));
        return;
    }
    if (m_targetPos->value() != m_cmd.target_position || m_profileVel->value() != m_cmd.profile_velocity) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("触发使用已确认的数值。输入框里还有未确认的修改。"));
    }
    m_cmd.pp_trigger_seq += 1;
    m_cmd.target_seq += 1;
    publishCommand();
    appendLog(QStringLiteral("GUI"),
              QStringLiteral("PP 触发定位，0x607A=%1，0x6081=%2，控制字 bit4。")
                  .arg(m_cmd.target_position)
                  .arg(m_cmd.profile_velocity));
}

void MainWindow::setJog(int direction)
{
    if (direction != 0) {
        const uint16_t object = m_cmd.mode == LC402_MODE_CSV ? 0x60FF : 0x607A;
        if (m_cmd.mode != LC402_MODE_CSP && m_cmd.mode != LC402_MODE_CSV) {
            appendLog(QStringLiteral("GUI"), QStringLiteral("点动只在 CSP 或 CSV 下生效。"));
            return;
        }
        if (!motionAllowed(object)) {
            appendLog(QStringLiteral("GUI"), QStringLiteral("当前不能点动。需要运行使能，并且 PDO 里有对应对象。"));
            return;
        }
    }
    if (m_cmd.jog == static_cast<int8_t>(direction)) {
        publishCommand();
        return;
    }
    m_cmd.jog = static_cast<int8_t>(direction);
    publishCommand();
    if (direction == 0) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("松开点动。"));
    } else if (m_cmd.mode == LC402_MODE_CSV) {
        const int speed = m_cmd.target_velocity < 0 ? -m_cmd.target_velocity : m_cmd.target_velocity;
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("按住点动 %1，0x60FF 使用已确认速度 %2。").arg(direction > 0 ? "+" : "−").arg(speed));
    } else {
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("按住点动 %1，CSP 按已确认的 0x6081 = %2 插补。")
                      .arg(direction > 0 ? "+" : "−")
                      .arg(m_cmd.profile_velocity));
    }
}

/* 把当前从站和 PDO 组写入 config，再拉起同目录的 lc402_rt。扫描结果来自从站，不读 ESI。 */
void MainWindow::startCycle()
{
    if (m_stopping || m_rt.state() != QProcess::NotRunning) {
        return;
    }
    if (ensureShm()) {
        const uint32_t pid = __atomic_load_n(&m_shm->rt_pid, __ATOMIC_ACQUIRE);
        if (lc402_rt_is_running(pid)) {
            QMessageBox::warning(this, QStringLiteral("周期进程"),
                                 QStringLiteral("周期进程 pid %1 已在运行。先停止它，再启动。").arg(pid));
            m_start->setEnabled(false);
            m_stop->setEnabled(true);
            setCommConfigEnabled(false);
            return;
        }
    }
    const int slaveIndex = selectedSlaveIndex();
    const LcMapGroup *rx = selectedGroup(true);
    const LcMapGroup *tx = selectedGroup(false);
    if (slaveIndex < 0 || !rx || !tx || rx->entries.isEmpty() || tx->entries.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("没有 PDO"), QStringLiteral("先扫描总线，并从电机里选一组 RxPDO 和 TxPDO。"));
        return;
    }
    if (m_slaves.at(slaveIndex).position != m_loadedPosition) {
        QMessageBox::warning(this, QStringLiteral("站号"), QStringLiteral("这组 PDO 不是当前从站的。重新扫描这一站。"));
        return;
    }
    if (rx->entries.size() > LC402_MAX_ENTRIES || tx->entries.size() > LC402_MAX_ENTRIES) {
        QMessageBox::warning(this, QStringLiteral("PDO"), QStringLiteral("条目超过 %1。").arg(LC402_MAX_ENTRIES));
        return;
    }
    const QString error = applyDraft(true);
    if (!error.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("参数"), error);
        appendLog(QStringLiteral("GUI"), QStringLiteral("启动被拒绝：%1").arg(error));
        return;
    }
    if (!ensureShm()) {
        QMessageBox::warning(this, QStringLiteral("共享内存"), QStringLiteral("创建共享内存失败。"));
        return;
    }
    const LcSlave &slave = m_slaves.at(slaveIndex);
    lc402_config_t cfg{};
    cfg.magic = LC402_SHM_MAGIC;
    cfg.vendor_id = slave.vendor;
    cfg.product_code = slave.product;
    cfg.revision_no = slave.revision;
    cfg.alias = 0;
    cfg.position = slave.position;
    cfg.rx_pdo_index = rx->index;
    cfg.tx_pdo_index = tx->index;
    cfg.period_ns = static_cast<uint32_t>(m_periodUs->value()) * 1000u;
    cfg.use_dc = m_dc->isChecked() ? 1 : 0;
    cfg.dc_assign_activate = static_cast<uint16_t>(m_assign->value());
    cfg.dc_sync0_shift_ns = static_cast<uint32_t>(m_shift->value());
    cfg.n_rx = static_cast<uint8_t>(rx->entries.size());
    cfg.n_tx = static_cast<uint8_t>(tx->entries.size());
    cfg.op_mode = static_cast<int8_t>(m_cmd.mode);
    std::snprintf(cfg.device_name, sizeof cfg.device_name, "%s", slave.name.toUtf8().constData());
    for (int i = 0; i < rx->entries.size(); ++i) {
        cfg.rx[i].index = rx->entries.at(i).index;
        cfg.rx[i].subindex = rx->entries.at(i).sub;
        cfg.rx[i].bit_len = rx->entries.at(i).bits;
        std::snprintf(cfg.rx[i].name, sizeof cfg.rx[i].name, "%s", rx->entries.at(i).name.toUtf8().constData());
    }
    for (int i = 0; i < tx->entries.size(); ++i) {
        cfg.tx[i].index = tx->entries.at(i).index;
        cfg.tx[i].subindex = tx->entries.at(i).sub;
        cfg.tx[i].bit_len = tx->entries.at(i).bits;
        std::snprintf(cfg.tx[i].name, sizeof cfg.tx[i].name, "%s", tx->entries.at(i).name.toUtf8().constData());
    }
    lc402_seq_store(&m_shm->config, &cfg, sizeof(cfg));
    __atomic_store_n(&m_shm->shutdown_request, 0u, __ATOMIC_RELEASE);
    publishCommand();
    m_commandAdopted = true;
    rememberAppliedText();
    refreshDirty();

    const QString program = QCoreApplication::applicationDirPath() + QStringLiteral("/lc402_rt");
    appendLog(QStringLiteral("GUI"),
              QStringLiteral("启动周期：站 %1 %2，厂商 0x%3，产品 0x%4，RxPDO 0x%5，TxPDO 0x%6，%7，周期 %8 µs，DC %9，AssignActivate 0x%10。")
                  .arg(slave.position)
                  .arg(slave.name)
                  .arg(slave.vendor, 8, 16, QLatin1Char('0'))
                  .arg(slave.product, 8, 16, QLatin1Char('0'))
                  .arg(rx->index, 4, 16, QLatin1Char('0'))
                  .arg(tx->index, 4, 16, QLatin1Char('0'))
                  .arg(appliedSummary())
                  .arg(m_periodUs->value())
                  .arg(m_dc->isChecked() ? QStringLiteral("开") : QStringLiteral("关"))
                  .arg(m_assign->value(), 4, 16, QLatin1Char('0')));
    m_rt.start(program, QStringList());
    if (!m_rt.waitForStarted(2000)) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("周期进程启动失败：%1").arg(program));
        QMessageBox::warning(this, QStringLiteral("周期进程"), QStringLiteral("启动失败：%1").arg(program));
        return;
    }
    m_start->setEnabled(false);
    m_stop->setEnabled(true);
    setCommConfigEnabled(false);
    if (m_cmd.mode == LC402_MODE_CSP || m_cmd.mode == LC402_MODE_PP) {
        appendLog(QStringLiteral("GUI"), QStringLiteral("位置模式进入运行使能后先保持实际位置，需要再确认一次。"));
    }
}

void MainWindow::stopCycle()
{
    if (m_stopping) {
        return;
    }
    m_stopping = true;
    const bool child = m_rt.state() != QProcess::NotRunning;
    uint32_t pid = 0;
    if (m_shm) {
        pid = __atomic_load_n(&m_shm->rt_pid, __ATOMIC_ACQUIRE);
    }
    const bool alien = !child && lc402_rt_is_running(pid);
    if (m_shm && (child || alien)) {
        m_cmd.goal = CIA402_GOAL_SWITCH_ON_DISABLED;
        m_cmd.goal_seq += 1;
        m_cmd.jog = 0;
        m_cmd.halt = 0;
        m_cmd.planner_abort_seq += 1;
        publishCommand();
        __atomic_store_n(&m_shm->shutdown_request, 1u, __ATOMIC_RELEASE);
        appendLog(QStringLiteral("GUI"), alien
                      ? QStringLiteral("停止已在运行的周期进程 pid %1，先下发断开电压。").arg(pid)
                      : QStringLiteral("停止周期，状态机目标改为断开电压。"));
    }
    if (child) {
        if (!m_rt.waitForFinished(3000)) {
            appendLog(QStringLiteral("GUI"), QStringLiteral("周期进程还没退出，发送 SIGTERM。"));
            m_rt.terminate();
            if (!m_rt.waitForFinished(1000)) {
                appendLog(QStringLiteral("GUI"), QStringLiteral("周期进程仍未退出，发送 SIGKILL。"));
                m_rt.kill();
                m_rt.waitForFinished(1000);
            }
        }
    } else if (alien) {
        ::kill(static_cast<pid_t>(pid), SIGTERM);
        for (int i = 0; i < 30 && lc402_rt_is_running(pid); ++i) {
            struct timespec pause;
            pause.tv_sec = 0;
            pause.tv_nsec = 100000000L;
            nanosleep(&pause, nullptr);
        }
        if (lc402_rt_is_running(pid)) {
            ::kill(static_cast<pid_t>(pid), SIGKILL);
            appendLog(QStringLiteral("GUI"), QStringLiteral("周期进程 pid %1 没有响应 SIGTERM，已发送 SIGKILL。").arg(pid));
        }
    }
    m_masterActive = false;
    const uint32_t stillPid = m_shm ? __atomic_load_n(&m_shm->rt_pid, __ATOMIC_ACQUIRE) : 0u;
    const bool still = lc402_rt_is_running(stillPid);
    if (m_start) {
        m_start->setEnabled(!still && m_scan.state() == QProcess::NotRunning);
        m_stop->setEnabled(still);
    }
    setCommConfigEnabled(!still && m_scan.state() == QProcess::NotRunning);
    updateMachineButtons();
    m_stopping = false;
}

void MainWindow::poll()
{
    ++m_pollTick;
    const auto drainErr = [this](QProcess &proc) {
        const QString text = QString::fromUtf8(proc.readAllStandardError()).trimmed();
        if (!text.isEmpty()) {
            appendLog(QStringLiteral("RT"), text);
        }
    };
    drainErr(m_rt);
    drainErr(m_scan);
    drainRtLog();
    if (m_pollTick % 10 == 0) {
        pollIgh();
    }
    if (m_scan.state() != QProcess::NotRunning) {
        m_state->setText(QStringLiteral("正在扫描"));
        m_state->setStyleSheet(QStringLiteral("background:#8a5a00;color:white;font-size:22px;border-radius:6px;"));
        return;
    }
    const bool child = m_rt.state() != QProcess::NotRunning;
    const uint32_t rtPid = m_shm ? __atomic_load_n(&m_shm->rt_pid, __ATOMIC_ACQUIRE) : 0u;
    const bool alien = !child && lc402_rt_is_running(rtPid);
    const bool running = child || alien;
    if (alien && !m_stopping && m_stop && !m_stop->isEnabled()) {
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("接到已在运行的周期进程 pid %1。").arg(rtPid));
        if (!m_commandAdopted) {
            m_commandAdopted = adoptCommand();
        }
        m_start->setEnabled(false);
        m_stop->setEnabled(true);
        setCommConfigEnabled(false);
    }
    if (!running) {
        m_masterActive = false;
        m_ciaState = 0;
        m_modeViaSdo = false;
        m_modeDisplay = 0;
        if (!m_stopping && m_stop && m_stop->isEnabled()) {
            m_stop->setEnabled(false);
            m_start->setEnabled(m_scan.state() == QProcess::NotRunning);
            setCommConfigEnabled(m_scan.state() == QProcess::NotRunning);
        }
        if (m_state->text() != QStringLiteral("周期未运行")) {
            m_state->setText(QStringLiteral("周期未运行"));
            m_state->setStyleSheet(QStringLiteral("background:#444;color:white;font-size:22px;border-radius:6px;"));
        }
        updateMachineButtons();
        return;
    }

    if (!m_commandAdopted) {
        m_commandAdopted = adoptCommand();
        if (!m_commandAdopted) {
            return;
        }
    }

    int jog = 0;
    if (!m_plannerPageActive) {
        if (m_jogNeg && m_jogNeg->isEnabled() && m_jogNeg->isDown()) {
            jog = -1;
        } else if (m_jogPos && m_jogPos->isEnabled() && m_jogPos->isDown()) {
            jog = 1;
        }
        const uint16_t jogObject = m_cmd.mode == LC402_MODE_CSV ? 0x60FF : 0x607A;
        if (jog != 0 && !motionAllowed(jogObject)) {
            jog = 0;
        }
    }
    m_cmd.jog = static_cast<int8_t>(jog);
    if (m_plannerPageActive) {
        m_cmd.planner_enable = 1;
        m_cmd.mode = LC402_MODE_CSP;
    }
    publishCommand();

    lc402_status_t status;
    if (!m_shm || !lc402_seq_load(&m_shm->status, &status, sizeof status)) {
        return;
    }
    m_masterActive = status.master_active != 0;
    m_ciaState = status.cia_state;
    m_modeViaSdo = status.mode_via_sdo != 0;
    m_modeDisplay = status.mode_display;
    const auto state = static_cast<cia402_state_t>(status.cia_state);
    m_state->setText(m_masterActive ? QString::fromUtf8(cia402_state_name(state)) : QStringLiteral("主站未激活"));
    QString color = QStringLiteral("#555");
    if (m_masterActive && state == CIA402_OPERATION_ENABLED) {
        color = QStringLiteral("#1b7f3a");
    } else if (m_masterActive && (state == CIA402_FAULT || state == CIA402_FAULT_REACTION_ACTIVE)) {
        color = QStringLiteral("#a32020");
    } else if (m_masterActive) {
        color = QStringLiteral("#8a5a00");
    }
    m_state->setStyleSheet(QStringLiteral("background:%1;color:white;font-size:22px;border-radius:6px;").arg(color));
    m_bus->setText(QStringLiteral("链路 %1    在线 %2    响应从站 %3    AL 0x%4    工作计数器 %5%6")
                       .arg(status.link_up ? QStringLiteral("UP") : QStringLiteral("DOWN"))
                       .arg(status.online ? QStringLiteral("是") : QStringLiteral("否"))
                       .arg(status.slaves_responding)
                       .arg(status.al_state, 2, 16, QLatin1Char('0'))
                       .arg(status.wc_complete ? QStringLiteral("完整") : QStringLiteral("不完整"))
                       .arg(status.timed_out ? QStringLiteral("    状态超时") : QString()));
    const uint32_t map = status.pdo_map;
    const QString error = (map & LC402_MAP_ERROR)
        ? QStringLiteral("0x%1").arg(status.error_code, 4, 16, QLatin1Char('0'))
        : QStringLiteral("未映射");
    QString modeDisplay;
    if (map & LC402_MAP_MODE_DISP) {
        modeDisplay = QString::number(status.mode_display);
    } else if (status.mode_via_sdo && status.mode_display != 0) {
        modeDisplay = QStringLiteral("%1（SDO）").arg(status.mode_display);
    } else if (status.mode_via_sdo) {
        modeDisplay = QStringLiteral("在读");
    } else {
        modeDisplay = QStringLiteral("未映射");
    }
    m_words->setText(QStringLiteral("状态字 0x6041 = 0x%1    控制字 0x6040 = 0x%2    错误码 0x603F = %3    模式显示 0x6061 = %4 / 命令 %5")
                         .arg(status.statusword, 4, 16, QLatin1Char('0'))
                         .arg(status.controlword, 4, 16, QLatin1Char('0'))
                         .arg(error)
                         .arg(modeDisplay)
                         .arg(status.mode_command));
    QStringList motion;
    if (map & LC402_MAP_POS_ACTUAL) {
        motion << QStringLiteral("0x6064 实际位置 %1").arg(status.actual_position);
    }
    if (map & LC402_MAP_VEL_ACTUAL) {
        motion << QStringLiteral("0x606C 实际速度 %1").arg(status.actual_velocity);
    }
    if (map & LC402_MAP_TRQ_ACTUAL) {
        motion << QStringLiteral("0x6077 实际转矩 %1").arg(status.actual_torque);
    }
    if (motion.isEmpty()) {
        motion << QStringLiteral("当前 TxPDO 没有 0x6064 / 0x606C / 0x6077，反馈不刷新。");
    }
    m_motion->setText(motion.join(QStringLiteral("    ")));
    if (status.detail[0] != '\0') {
        m_detail->setText(QString::fromUtf8(status.detail));
    }
    updatePlannerFeedback(status);
    updateHandwheelFeedback(status);
    updateMachineButtons();
}

/* 位置规划页：锁定 CSP 的说明、限制输入和「下发并执行 / 停止并保持」。
   限制 spin 的 valueChanged 只调用 writePlannerLimits()，不会加 planner_seq。 */
QWidget *MainWindow::buildPlannerPage(QWidget *parent)
{
    auto *page = new QWidget(parent);
    auto *root = new QVBoxLayout(page);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    m_plannerLock = new QLabel(QStringLiteral("本页已锁定为 CSP（模式 8）。限制当场写入，不会启动运动；只有按下「下发并执行」才开始规划。"), page);
    m_plannerLock->setWordWrap(true);
    m_plannerLock->setStyleSheet(QStringLiteral("background:#1b4f8a;color:white;padding:8px;border-radius:6px;font-weight:bold;"));
    root->addWidget(m_plannerLock);

    auto *form = new QFormLayout();
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_plannerTarget = new QSpinBox(page);
    m_plannerVmax = new QSpinBox(page);
    m_plannerAmax = new QSpinBox(page);
    m_plannerJmax = new QSpinBox(page);
    m_plannerTarget->setRange(-2000000000, 2000000000);
    m_plannerTarget->setSuffix(QStringLiteral(" 计数"));
    m_plannerVmax->setRange(0, 2000000000);
    m_plannerVmax->setValue(m_cmd.planner_vmax > 0 ? m_cmd.planner_vmax : 5000);
    m_plannerVmax->setSuffix(QStringLiteral(" 计数/秒"));
    m_plannerAmax->setRange(0, 2000000000);
    m_plannerAmax->setValue(m_cmd.planner_amax > 0 ? m_cmd.planner_amax : 20000);
    m_plannerAmax->setSuffix(QStringLiteral(" 计数/秒²"));
    m_plannerJmax->setRange(0, 2000000000);
    m_plannerJmax->setValue(m_cmd.planner_jmax >= 0 ? m_cmd.planner_jmax : 200000);
    m_plannerJmax->setSuffix(QStringLiteral(" 计数/秒³"));
    m_plannerPref = new QComboBox(page);
    m_plannerPref->addItem(QStringLiteral("自动（S→梯形→三角）"), TRAJ_PREF_AUTO);
    m_plannerPref->addItem(QStringLiteral("仅 S 曲线"), TRAJ_PREF_SCURVE);
    m_plannerPref->addItem(QStringLiteral("仅梯形/三角"), TRAJ_PREF_TRAP);
    m_plannerVmax->setToolTip(QStringLiteral("最大速度。立即写入共享内存，并同步到 0x6081 / 轮廓速度。只对下一次下发生效。"));
    m_plannerAmax->setToolTip(QStringLiteral("最大加速度。立即写入，只对下一次下发生效。"));
    m_plannerJmax->setToolTip(QStringLiteral("最大加加速度（jerk）。为 0 时自动模式会回退到梯形。仅 S 曲线模式则为规划失败。"));
    m_plannerTarget->setToolTip(QStringLiteral("终末位置。按下「下发并执行」后，电机从当前指令位置按限制运行到这里。"));
    form->addRow(QStringLiteral("终末位置"), m_plannerTarget);
    form->addRow(QStringLiteral("最大速度"), m_plannerVmax);
    form->addRow(QStringLiteral("最大加速度"), m_plannerAmax);
    form->addRow(QStringLiteral("最大加加速度"), m_plannerJmax);
    form->addRow(QStringLiteral("曲线选择"), m_plannerPref);
    root->addLayout(form);

    m_plannerHint = new QLabel(QStringLiteral("请先在「伺服控制」页进入运行使能。改限制不会重规划正在进行的运动。S 曲线失败时，自动模式会回退到梯形，极短位移再退化成三角速度轮廓。"), page);
    m_plannerHint->setWordWrap(true);
    root->addWidget(m_plannerHint);

    auto *btnRow = new QHBoxLayout();
    m_plannerGo = new QPushButton(QStringLiteral("下发并执行"), page);
    m_plannerStop = new QPushButton(QStringLiteral("停止并保持"), page);
    btnRow->addWidget(m_plannerGo);
    btnRow->addWidget(m_plannerStop);
    root->addLayout(btnRow);

    m_plannerState = new QLabel(QStringLiteral("伺服状态：周期未运行"), page);
    m_plannerActual = new QLabel(QStringLiteral("实际位置：—"), page);
    m_plannerCmd = new QLabel(QStringLiteral("指令位置：—"), page);
    m_plannerVel = new QLabel(QStringLiteral("指令速度：—"), page);
    m_plannerShape = new QLabel(QStringLiteral("轮廓形状：空闲"), page);
    m_plannerReason = new QLabel(QStringLiteral("说明：尚未规划。"), page);
    for (QLabel *lab : {m_plannerState, m_plannerActual, m_plannerCmd, m_plannerVel, m_plannerShape, m_plannerReason}) {
        lab->setWordWrap(true);
        root->addWidget(lab);
    }
    root->addStretch(1);

#if defined(LC402_TOUCH_UI)
    makeTouchSpin(m_plannerTarget);
    makeTouchSpin(m_plannerVmax);
    makeTouchSpin(m_plannerAmax);
    makeTouchSpin(m_plannerJmax);
    makeTouchCombo(m_plannerPref);
    makeTouchButton(m_plannerGo, kTouchMinH, 88);
    makeTouchButton(m_plannerStop, kTouchMinH, 88);
    m_plannerLock->setMinimumHeight(56);
#endif

    connect(m_plannerGo, &QPushButton::clicked, this, &MainWindow::startPlannerMove);
    connect(m_plannerStop, &QPushButton::clicked, this, &MainWindow::stopPlannerMove);
    const QList<QSpinBox *> limits = {m_plannerVmax, m_plannerAmax, m_plannerJmax};
    for (QSpinBox *spin : limits) {
        connect(spin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) {
            if (!m_updating) {
                writePlannerLimits();
            }
        });
    }
    connect(m_plannerPref, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        if (!m_updating) {
            writePlannerLimits();
        }
    });
    return page;
}

void MainWindow::plannerTabChanged(int index)
{
    setPlannerPageActive(m_plannerTabIndex >= 0 && index == m_plannerTabIndex);
    setHandwheelPageActive(m_hwTabIndex >= 0 && index == m_hwTabIndex);
}

/* 切入该页：禁用模式框、写成 CSP、planner_enable=1 并立刻下发限制。
   切走：清掉 enable 和点动，周期进程会取消轮廓，改回伺服页的恒速/点动路径。 */
void MainWindow::setPlannerPageActive(bool active)
{
    if (m_plannerPageActive == active) {
        m_cmd.planner_enable = active ? 1 : 0;
        if (active) {
            writePlannerLimits();
        } else {
            publishCommand();
        }
        return;
    }
    m_plannerPageActive = active;
    m_cmd.planner_enable = active ? 1 : 0;
    m_cmd.jog = 0;
    if (active) {
        m_cmd.hw_enable = 0;
    }
    if (m_mode) {
        m_mode->setEnabled(!active && !m_hwPageActive);
    }
    if (active) {
        writePlannerLimits();
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("进入位置规划页，已锁定 CSP。限制已写入，等待下发终末位置。"));
    } else {
        publishCommand();
        appendLog(QStringLiteral("GUI"), QStringLiteral("离开位置规划页，恢复伺服控制页的 CSP / 点动行为。"));
    }
}

/* 把 vmax/amax/jmax/pref 写入 command，并同步 profile_velocity。不加 planner_seq。 */
void MainWindow::writePlannerLimits()
{
    if (m_plannerVmax) {
        m_cmd.planner_vmax = m_plannerVmax->value();
    }
    if (m_plannerAmax) {
        m_cmd.planner_amax = m_plannerAmax->value();
    }
    if (m_plannerJmax) {
        m_cmd.planner_jmax = m_plannerJmax->value();
    }
    if (m_plannerPref) {
        m_cmd.planner_pref = static_cast<uint8_t>(m_plannerPref->currentData().toInt());
    }
    m_cmd.profile_velocity = m_cmd.planner_vmax;
    if (m_profileVel && m_profileVel->value() != m_cmd.profile_velocity) {
        m_updating = true;
        m_profileVel->setValue(m_cmd.profile_velocity);
        m_updating = false;
    }
    if (m_plannerPageActive) {
        m_cmd.mode = LC402_MODE_CSP;
        m_cmd.planner_enable = 1;
        if (m_mode) {
            const int idx = m_mode->findData(LC402_MODE_CSP);
            if (idx >= 0 && m_mode->currentIndex() != idx) {
                m_updating = true;
                m_mode->setCurrentIndex(idx);
                m_updating = false;
                updateParamVisibility();
                fillPdoTable();
                updateHint();
            }
        }
    }
    publishCommand();
    refreshDirty();
}

/* 「下发并执行」：先刷新限制，再把终末位置写入并递增 planner_seq。 */
void MainWindow::startPlannerMove()
{
    if (!m_plannerPageActive) {
        setPlannerPageActive(true);
    }
    writePlannerLimits();
    if (m_cmd.mode != LC402_MODE_CSP || !motionAllowed(0x607A)) {
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("位置规划需要周期运行、运行使能、模式为 CSP，并且 PDO 映射了 0x607A。"));
        return;
    }
    if (m_modeViaSdo && m_modeDisplay != 0 && m_modeDisplay != LC402_MODE_CSP) {
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("驱动尚未进入 CSP。若 0x6060 需在未使能时写入，请先在伺服控制页断开电压后再确认模式。"));
        return;
    }
    if (m_plannerTarget) {
        m_cmd.planner_target = m_plannerTarget->value();
    }
    m_cmd.jog = 0;
    m_cmd.planner_seq += 1;
    publishCommand();
    appendLog(QStringLiteral("GUI"),
              QStringLiteral("下发并执行：终末位置 %1，vmax=%2，amax=%3，jmax=%4，曲线 %5。")
                  .arg(m_cmd.planner_target)
                  .arg(m_cmd.planner_vmax)
                  .arg(m_cmd.planner_amax)
                  .arg(m_cmd.planner_jmax)
                  .arg(m_plannerPref ? m_plannerPref->currentText() : QString()));
}

void MainWindow::stopPlannerMove()
{
    m_cmd.jog = 0;
    m_cmd.planner_abort_seq += 1;
    publishCommand();
    appendLog(QStringLiteral("GUI"), QStringLiteral("请求停止位置规划并保持当前指令位置。"));
}

void MainWindow::updatePlannerFeedback(const lc402_status_t &status)
{
    if (!m_plannerState) {
        return;
    }
    const auto state = static_cast<cia402_state_t>(status.cia_state);
    const QString stateText = status.master_active
        ? QString::fromUtf8(cia402_state_name(state))
        : QStringLiteral("周期未运行");
    m_plannerState->setText(QStringLiteral("伺服状态：%1    模式显示 %2")
                                .arg(stateText)
                                .arg(status.mode_display));
    m_plannerActual->setText(QStringLiteral("实际位置：%1 计数").arg(status.actual_position));
    m_plannerCmd->setText(QStringLiteral("指令位置：%1 计数    剩余 %2")
                              .arg(status.target_position)
                              .arg(status.planner_remaining));
    m_plannerVel->setText(QStringLiteral("指令速度：%1 计数/秒").arg(status.planner_cmd_vel));
    QString shape;
    switch (status.planner_shape) {
    case TRAJ_SHAPE_SCURVE: shape = QStringLiteral("S 曲线"); break;
    case TRAJ_SHAPE_TRAP: shape = QStringLiteral("梯形"); break;
    case TRAJ_SHAPE_TRI: shape = QStringLiteral("三角"); break;
    case TRAJ_SHAPE_HOLD: shape = QStringLiteral("保持"); break;
    case TRAJ_SHAPE_FAILED: shape = QStringLiteral("规划失败"); break;
    default: shape = status.planner_active ? QStringLiteral("运行中") : QStringLiteral("空闲"); break;
    }
    if (status.planner_active) {
        shape += QStringLiteral("（正在执行）");
    }
    m_plannerShape->setText(QStringLiteral("轮廓形状：%1").arg(shape));
    const QString reason = QString::fromUtf8(status.planner_reason);
    m_plannerReason->setText(reason.isEmpty() ? QStringLiteral("说明：尚未规划。")
                                              : QStringLiteral("说明：%1").arg(reason));
}

/* 虚拟手轮页：进入即锁定 CSP，当场写入 vmax/amax 并 hw_enable=1，
   把 demand 同步到当前指令位置；只有转动圆盘才累加 demand。
   换挡按钮提供 x1 / x10，100 及以上倍率由手动输入（整数，非法则提示且不改）。 */
QWidget *MainWindow::buildHandwheelPage(QWidget *parent)
{
    auto *page = new QWidget(parent);
    auto *root = new QVBoxLayout(page);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    m_hwLock = new QLabel(QStringLiteral("本页已锁定为 CSP（模式 8）。限制当场写入；只有转动圆盘才运动。限速时允许指令滞后于手轮，停转后再按同样限制追上。"), page);
    m_hwLock->setWordWrap(true);
    m_hwLock->setStyleSheet(QStringLiteral("background:#1b4f8a;color:white;padding:8px;border-radius:6px;font-weight:bold;"));
    root->addWidget(m_hwLock);

    m_hwDial = new HandwheelDial(page);
    m_hwDial->setMinimumSize(200, 200);
    auto *dialRow = new QHBoxLayout();
    dialRow->addStretch(1);
    dialRow->addWidget(m_hwDial, 0, Qt::AlignCenter);
    dialRow->addStretch(1);
    root->addLayout(dialRow);

    auto *gearRow = new QHBoxLayout();
    gearRow->setSpacing(6);
    m_hwGear1 = new QPushButton(QStringLiteral("x1"), page);
    m_hwGear10 = new QPushButton(QStringLiteral("x10"), page);
    m_hwGear1->setCheckable(true);
    m_hwGear10->setCheckable(true);
    m_hwGear1->setChecked(true);
    gearRow->addWidget(m_hwGear1);
    gearRow->addWidget(m_hwGear10);
    m_hwGearEdit = new QLineEdit(page);
    m_hwGearEdit->setPlaceholderText(QStringLiteral("手动 ≥100"));
    m_hwGearEdit->setClearButtonEnabled(true);
    m_hwGearApply = new QPushButton(QStringLiteral("应用倍率"), page);
    gearRow->addWidget(m_hwGearEdit, 1);
    gearRow->addWidget(m_hwGearApply);
    root->addLayout(gearRow);

    m_hwGearLabel = new QLabel(page);
    m_hwGearLabel->setWordWrap(true);
    root->addWidget(m_hwGearLabel);
    m_hwGearError = new QLabel(page);
    m_hwGearError->setWordWrap(true);
    m_hwGearError->setStyleSheet(QStringLiteral("color:#b00020;font-weight:bold;"));
    m_hwGearError->hide();
    root->addWidget(m_hwGearError);

    auto *form = new QFormLayout();
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_hwVmax = new QSpinBox(page);
    m_hwAmax = new QSpinBox(page);
    m_hwVmax->setRange(0, 2000000000);
    m_hwVmax->setValue(m_cmd.hw_vmax > 0 ? m_cmd.hw_vmax : 5000);
    m_hwVmax->setSuffix(QStringLiteral(" 计数/秒"));
    m_hwAmax->setRange(0, 2000000000);
    m_hwAmax->setValue(m_cmd.hw_amax > 0 ? m_cmd.hw_amax : 20000);
    m_hwAmax->setSuffix(QStringLiteral(" 计数/秒²"));
    m_hwVmax->setToolTip(QStringLiteral("手轮跟随的最大速度。改后立即写入，下一拍生效。"));
    m_hwAmax->setToolTip(QStringLiteral("手轮跟随的最大加速度。改后立即写入，下一拍生效。"));
    form->addRow(QStringLiteral("最大速度"), m_hwVmax);
    form->addRow(QStringLiteral("最大加速度"), m_hwAmax);
    root->addLayout(form);

    m_hwHint = new QLabel(QStringLiteral("请先在「伺服控制」页进入运行使能。默认一圈 100000 脉冲（x1）；x10 为一圈 100 万脉冲。手动输入只接受不小于 100 的整数。"), page);
    m_hwHint->setWordWrap(true);
    root->addWidget(m_hwHint);

    m_hwStop = new QPushButton(QStringLiteral("停止并保持"), page);
    root->addWidget(m_hwStop);

    m_hwState = new QLabel(QStringLiteral("伺服状态：周期未运行"), page);
    m_hwDemand = new QLabel(QStringLiteral("手轮目标：—"), page);
    m_hwCmd = new QLabel(QStringLiteral("指令位置：—"), page);
    m_hwLag = new QLabel(QStringLiteral("滞后：—"), page);
    m_hwVel = new QLabel(QStringLiteral("指令速度：—"), page);
    for (QLabel *lab : {m_hwState, m_hwDemand, m_hwCmd, m_hwLag, m_hwVel}) {
        lab->setWordWrap(true);
        root->addWidget(lab);
    }
    root->addStretch(1);

#if defined(LC402_TOUCH_UI)
    makeTouchButton(m_hwGear1, kTouchMinH, 72);
    makeTouchButton(m_hwGear10, kTouchMinH, 72);
    makeTouchButton(m_hwGearApply, kTouchMinH, 88);
    makeTouchButton(m_hwStop, kTouchMinH, 88);
    makeTouchSpin(m_hwVmax);
    makeTouchSpin(m_hwAmax);
    if (m_hwGearEdit) {
        m_hwGearEdit->setMinimumHeight(48);
        m_hwGearEdit->setMinimumWidth(0);
        m_hwGearEdit->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        QFont font = m_hwGearEdit->font();
        font.setPixelSize(16);
        m_hwGearEdit->setFont(font);
    }
    m_hwLock->setMinimumHeight(56);
#endif

    refreshHandwheelGearLabels();
    connect(m_hwDial, &HandwheelDial::turnsMoved, this, &MainWindow::onHandwheelTurns);
    connect(m_hwGear1, &QPushButton::clicked, this, [this]() { applyHandwheelGear(1, false); });
    connect(m_hwGear10, &QPushButton::clicked, this, [this]() { applyHandwheelGear(10, false); });
    connect(m_hwGearApply, &QPushButton::clicked, this, &MainWindow::applyManualHandwheelGear);
    connect(m_hwGearEdit, &QLineEdit::returnPressed, this, &MainWindow::applyManualHandwheelGear);
    connect(m_hwStop, &QPushButton::clicked, this, &MainWindow::stopHandwheelMove);
    connect(m_hwVmax, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) {
        if (!m_updating) {
            writeHandwheelLimits();
        }
    });
    connect(m_hwAmax, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) {
        if (!m_updating) {
            writeHandwheelLimits();
        }
    });
    return page;
}

void MainWindow::refreshHandwheelGearLabels()
{
    if (!m_hwGearLabel) {
        return;
    }
    const qint64 ppr = static_cast<qint64>(m_cmd.hw_pulses_per_rev > 0 ? m_cmd.hw_pulses_per_rev : 100000);
    const qint64 gear = m_cmd.hw_gear > 0 ? m_cmd.hw_gear : 1;
    m_hwGearLabel->setText(QStringLiteral("当前倍率：x%1    一圈脉冲：%2（= %3 × %1）")
                               .arg(gear)
                               .arg(ppr * gear)
                               .arg(ppr));
    if (m_hwGear1) {
        m_hwGear1->setChecked(gear == 1);
    }
    if (m_hwGear10) {
        m_hwGear10->setChecked(gear == 10);
    }
}

void MainWindow::applyHandwheelGear(int gear, bool fromManual)
{
    if (gear != 1 && gear != 10 && gear < 100) {
        return;
    }
    m_cmd.hw_gear = gear;
    if (m_cmd.hw_pulses_per_rev <= 0) {
        m_cmd.hw_pulses_per_rev = 100000;
    }
    if (m_hwGearError) {
        m_hwGearError->hide();
        m_hwGearError->clear();
    }
    if (fromManual && m_hwGearEdit) {
        m_hwGearEdit->setText(QString::number(gear));
    }
    refreshHandwheelGearLabels();
    if (m_hwPageActive) {
        writeHandwheelLimits();
    }
    appendLog(QStringLiteral("GUI"), QStringLiteral("虚拟手轮倍率改为 x%1，一圈 %2 脉冲。")
                                          .arg(gear)
                                          .arg(static_cast<qint64>(m_cmd.hw_pulses_per_rev) * gear));
}

void MainWindow::applyManualHandwheelGear()
{
    if (!m_hwGearEdit) {
        return;
    }
    bool ok = false;
    const QString text = m_hwGearEdit->text().trimmed();
    const int gear = text.toInt(&ok);
    if (!ok || gear < 100) {
        if (m_hwGearError) {
            m_hwGearError->setText(QStringLiteral("手动倍率必须是不小于 100 的整数，当前倍率未改。"));
            m_hwGearError->show();
        }
        appendLog(QStringLiteral("GUI"), QStringLiteral("虚拟手轮手动倍率无效：%1").arg(text.isEmpty() ? QStringLiteral("（空）") : text));
        refreshHandwheelGearLabels();
        return;
    }
    applyHandwheelGear(gear, true);
}

void MainWindow::setHandwheelPageActive(bool active)
{
    if (m_hwPageActive == active) {
        m_cmd.hw_enable = active ? 1 : 0;
        if (active) {
            writeHandwheelLimits();
        } else {
            publishCommand();
        }
        return;
    }
    m_hwPageActive = active;
    m_cmd.hw_enable = active ? 1 : 0;
    m_cmd.jog = 0;
    m_hwPulseFrac = 0.0;
    m_hwStopPending = false;
    if (active) {
        m_cmd.planner_enable = 0;
    }
    if (m_mode) {
        m_mode->setEnabled(!active && !m_plannerPageActive);
    }
    if (m_hwDial) {
        m_hwDial->resetTracking();
    }
    if (active) {
        syncHandwheelDemandFromStatus();
        writeHandwheelLimits();
        appendLog(QStringLiteral("GUI"),
                  QStringLiteral("进入虚拟手轮页，已锁定 CSP。限制已写入，demand 已同步到当前指令位置。"));
    } else {
        publishCommand();
        appendLog(QStringLiteral("GUI"), QStringLiteral("离开虚拟手轮页，恢复伺服控制页的 CSP / 点动行为。"));
    }
}

void MainWindow::syncHandwheelDemandFromStatus()
{
    int32_t pos = 0;
    if (m_shm) {
        lc402_status_t status{};
        if (lc402_seq_load(&m_shm->status, &status, sizeof status)) {
            pos = status.target_position;
        }
    }
    m_cmd.hw_demand = pos;
    m_hwPulseFrac = 0.0;
}

void MainWindow::writeHandwheelLimits()
{
    if (m_hwVmax) {
        m_cmd.hw_vmax = m_hwVmax->value();
    }
    if (m_hwAmax) {
        m_cmd.hw_amax = m_hwAmax->value();
    }
    if (m_cmd.hw_pulses_per_rev <= 0) {
        m_cmd.hw_pulses_per_rev = 100000;
    }
    if (m_cmd.hw_gear <= 0) {
        m_cmd.hw_gear = 1;
    }
    if (m_hwPageActive) {
        m_cmd.mode = LC402_MODE_CSP;
        m_cmd.hw_enable = 1;
        m_cmd.planner_enable = 0;
        if (m_mode) {
            const int idx = m_mode->findData(LC402_MODE_CSP);
            if (idx >= 0 && m_mode->currentIndex() != idx) {
                m_updating = true;
                m_mode->setCurrentIndex(idx);
                m_updating = false;
                updateParamVisibility();
                fillPdoTable();
                updateHint();
            }
        }
    }
    publishCommand();
    refreshDirty();
}

void MainWindow::onHandwheelTurns(double turns)
{
    if (!m_hwPageActive || m_hwStopPending || turns == 0.0) {
        return;
    }
    const double ppr = m_cmd.hw_pulses_per_rev > 0 ? static_cast<double>(m_cmd.hw_pulses_per_rev) : 100000.0;
    const double gear = m_cmd.hw_gear > 0 ? static_cast<double>(m_cmd.hw_gear) : 1.0;
    m_hwPulseFrac += turns * ppr * gear;
    const qint64 delta = static_cast<qint64>(m_hwPulseFrac >= 0.0 ? std::floor(m_hwPulseFrac + 1e-9)
                                                                  : std::ceil(m_hwPulseFrac - 1e-9));
    if (delta == 0) {
        return;
    }
    m_hwPulseFrac -= static_cast<double>(delta);
    m_cmd.hw_demand += delta;
    publishCommand();
}

void MainWindow::stopHandwheelMove()
{
    m_hwStopPending = true;
    m_hwPulseFrac = 0.0;
    m_cmd.jog = 0;
    m_cmd.hw_stop_seq += 1;
    publishCommand();
    appendLog(QStringLiteral("GUI"), QStringLiteral("请求虚拟手轮停止并保持：按最大加速度减速，停稳后放弃剩余滞后。"));
}

void MainWindow::updateHandwheelFeedback(const lc402_status_t &status)
{
    if (!m_hwState) {
        return;
    }
    const auto state = static_cast<cia402_state_t>(status.cia_state);
    const QString stateText = status.master_active
        ? QString::fromUtf8(cia402_state_name(state))
        : QStringLiteral("周期未运行");
    m_hwState->setText(QStringLiteral("伺服状态：%1    模式显示 %2")
                           .arg(stateText)
                           .arg(status.mode_display));
    /* 显示周期进程内部的 demand（指令 + 滞后）。界面累加的 hw_demand
       经原点映射后才是跟随目标，停止并保持后不要在这里改写 SHM 绝对值。 */
    const qint64 demand = status.hw_active
        ? (static_cast<qint64>(status.target_position) + status.hw_lag)
        : m_cmd.hw_demand;
    m_hwDemand->setText(QStringLiteral("手轮目标：%1 计数").arg(demand));
    m_hwCmd->setText(QStringLiteral("指令位置：%1 计数").arg(status.target_position));
    if (status.hw_active) {
        m_hwLag->setText(QStringLiteral("滞后：%1 计数（手轮目标减指令位置）").arg(status.hw_lag));
        m_hwVel->setText(QStringLiteral("指令速度：%1 计数/秒").arg(status.hw_cmd_vel));
    } else {
        m_hwLag->setText(QStringLiteral("滞后：—"));
        m_hwVel->setText(QStringLiteral("指令速度：—"));
    }
    if (m_hwStopPending && status.hw_active && status.hw_cmd_vel == 0 && status.hw_lag == 0) {
        m_hwStopPending = false;
        m_hwPulseFrac = 0.0;
    }
}
