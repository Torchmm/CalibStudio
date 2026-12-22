#include "MainWindow.hpp"
#include "CaptureDock.hpp"
#include "RigInspector.hpp"
#include "Timeline.hpp"
#include "LagPlot.hpp"
#include "ViWorkspace.hpp"
#include "PlaneSelector.hpp"
#include "LcWorkspace.hpp"
#include "LiWorkspace.hpp"
#include "LviWorkspace.hpp"
#include "CloudViewer.hpp"
#include "BagImport.hpp"
#include "ImportWizard.hpp"
#include "TransformDialog.hpp"
#include "TargetEditor.hpp"
namespace studio {
namespace {
QString str(const J &v) {
    return QString::fromStdString(v.get<string>());
}
QPushButton *button(QBoxLayout *l, QString text, QString name = {}) {
    auto b = new QPushButton(text);
    b->setObjectName(name);
    b->setCursor(Qt::PointingHandCursor);
    l->addWidget(b);
    return b;
}
QPlainTextEdit *readout() {
    auto edit = new QPlainTextEdit;
    edit->setReadOnly(true);
    edit->setLineWrapMode(QPlainTextEdit::WidgetWidth);
    edit->setPlaceholderText("暂无记录");
    return edit;
}
QButtonGroup *nav(QWidget *parent, QHBoxLayout *bar, QStringList labels, QString prefix) {
    auto group = new QButtonGroup(parent);
    for (int n = 0; n < labels.size(); n++) {
        auto b = button(bar, labels[n], prefix + QString::number(n));
        group->addButton(b, n);
        b->setCheckable(true);
        b->setProperty("navigation", true);
    }
    group->button(0)->setChecked(true);
    return group;
}
QPixmap logo() {
    QPixmap pm(80, 80);
    pm.fill(Qt::transparent);
    pm.setDevicePixelRatio(2);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.translate(20, 20);
    for (int i = 0; i < 6; i++) {
        p.rotate(60);
        p.setPen(QPen(QColor::fromHsv(167 + i * 6, 157, 234), 4, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(-10, -13), QPointF(6, -10));
    }
    p.setBrush(QColor("#81eddd"));
    p.setPen(Qt::NoPen);
    p.drawEllipse(QPointF(), 4, 4);
    return pm;
}
} // namespace
MainWindow::MainWindow() {
    setWindowTitle("CalibStudio   /   多传感器标定工作台");
    setWindowIcon(logo());
    resize(1480, 940);
    setAcceptDrops(true);
    mono = new Workspace(true);
    mono->setWindowFlags(Qt::Widget);
    setStyleSheet(mono->styleSheet() + R"(
 QWidget{alternate-background-color:#142236}
 QLabel#brand{font-size:18px;font-weight:700;color:#eef6ff}
 QPushButton[navigation="true"]{padding:9px 17px;background:transparent;border:0;color:#9fb6d0;font-size:14px;font-weight:600}
 QPushButton[navigation="true"]:checked{color:#63ead3;background:#183946;border-bottom:2px solid #42d9bf}
 QPushButton[navigation="true"]:hover{background:#1b3348}
 QLineEdit{padding:6px;border-radius:4px;background:#0b1624;border:1px solid #334961}
 QMenu::item{padding:8px 22px}QMenu::item:selected{background:#1b454e}
 QPlainTextEdit{padding:9px;font-size:13px}
 )");
    mono->setStyleSheet({});
    auto container = new QWidget;
    setCentralWidget(container);
    auto root = new QVBoxLayout(container);
    root->setSpacing(3);
    root->setContentsMargins(4, 4, 4, 4);
    auto header = new QHBoxLayout;
    header->setContentsMargins(8, 4, 8, 5);
    root->addLayout(header);
    auto icon = new QLabel;
    icon->setPixmap(logo());
    header->addWidget(icon);
    auto brand = new QLabel("CalibStudio");
    brand->setObjectName("brand");
    header->addWidget(brand);
    header->addSpacing(18);
    navigation = nav(this, header, {"单目内参", "多目外参", "相机–IMU", "LVI 联合"}, "nav");
    header->addStretch();
    auto captureBtn = button(header, "采集…", "openCapture");
    connect(captureBtn, &QPushButton::clicked, this, [this] { CaptureDock(this).exec(); });
    header->addWidget(mono->projectMenu);
    mono->projectMenu->menu()->addAction("ROS 数据桥…", this, [this] { BagImport(this).exec(); });
    mono->projectMenu->menu()->addAction("坐标与时钟换算…", this, [this] { TransformDialog(this).exec(); });
    mono->projectMenu->menu()->addAction("靶标编辑、检测与打印…", this, [this] {
        auto frame = mono->frame();
        auto path = frame ? QString::fromStdString((mono->request.root / fs::u8path(frame->path)).u8string())
                          : QString();
        TargetEditor editor(this, path);
        editor.exec();
    });
    create = button(header, "新建");
    header->addWidget(mono->openBtn);
    header->addWidget(mono->saveBtn);
    profiles = button(header, "内参档案", "profiles");
    load = button(header, "＋  导入数据", "primary");
    connect(load, &QPushButton::clicked, this, [this] { importData(); });
    connect(create, &QPushButton::clicked, this, [this] {
        if ((mono->request.frames.empty() && mono->catalog.empty()) ||
            QMessageBox::question(this, "新建工程", "关闭当前工作区？未保存的修改将丢失。") ==
                QMessageBox::Yes)
            mono->replaceInput({}, {});
    });
    connect(profiles, &QPushButton::clicked, this, &MainWindow::showProfiles);
    auto overlay = new QVBoxLayout(mono->canvas->viewport());
    dropZone = new QPushButton("＋   导入数据\n\n拖放照片、文件夹、视频或内参文件");
    dropZone->setStyleSheet("QPushButton{color:#83dece;background:#102532;border:1px dashed "
                            "#3b8082;padding:26px;font-size:14px}QPushButton:hover{background:#163843}");
    overlay->addWidget(dropZone, 0, Qt::AlignCenter);
    connect(dropZone, &QPushButton::clicked, load, &QPushButton::click);
    pages = new QStackedWidget;
    root->addWidget(pages, 1);
    pages->addWidget(mono);
    auto inspector = new QWidget;
    pages->addWidget(inspector);
    auto body = new QVBoxLayout(inspector);
    lvi = new QWidget;
    auto row = new QHBoxLayout(lvi);
    row->setContentsMargins(0, 2, 0, 5);
    subnav = nav(lvi, row, {"雷达–相机", "雷达–IMU", "三传感器联合", "独立验证"}, "lvi");
    row->addStretch();
    connect(button(row, "带入相机–IMU  →"), &QPushButton::clicked, navigation->button(2),
            &QAbstractButton::click);
    body->addWidget(lvi);
    auto stats = new QHBoxLayout;
    body->addLayout(stats);
    for (int i = 0; i < 5; i++) {
        auto b = button(stats, "—", "stat");
        metrics << b;
        connect(b, &QPushButton::clicked, this, [this] {
            evidence->setCurrentIndex(0);
            diagnostics->setFocus();
        });
    }
    vertical = new QSplitter(Qt::Vertical);
    body->addWidget(vertical, 1);
    columns = new QSplitter;
    vertical->addWidget(columns);
    auto left = new QWidget;
    auto side = new QVBoxLayout(left);
    side->setContentsMargins(0, 4, 6, 0);
    side->addWidget(new QLabel("数据清单    /    通道与样本"));
    search = new QLineEdit;
    search->setPlaceholderText("查找通道、文件或异常");
    side->addWidget(search);
    list = new QListWidget;
    list->setObjectName("records");
    side->addWidget(list, 1);
    columns->addWidget(left);
    auto middle = new QWidget;
    auto content = new QVBoxLayout(middle);
    content->setContentsMargins(5, 4, 5, 0);
    auto tools = new QHBoxLayout;
    content->addLayout(tools);
    tools->addWidget(new QLabel("原始图像    ·    滚轮缩放  /  双击复位"));
    tools->addStretch();
    rigBtn = button(tools, "同步组与板姿态…", "rigGroups");
    connect(rigBtn, &QPushButton::clicked, this, [this] { RigInspector(this).exec(); });
    timingBtn = button(tools, "IMU 时间质检…", "timeReview");
    connect(timingBtn, &QPushButton::clicked, this, [this] { Timeline(this).exec(); });
    lagBtn = button(tools, "时差扫描…", "timecheck");
    connect(lagBtn, &QPushButton::clicked, this, [this] { LagPlot(this).exec(); });
    viBtn = button(tools, "视惯联合…", "viSolve");
    connect(viBtn, &QPushButton::clicked, this, [this] { ViWorkspace(this).exec(); });
    planeBtn = button(tools, "靶标提取…", "planeSelect");
    connect(planeBtn, &QPushButton::clicked, this, [this] { PlaneSelector(this).exec(); });
    jointBtn = button(tools, "联合求解与投影…", "jointSolve");
    connect(jointBtn, &QPushButton::clicked, this, [this] { LviWorkspace(this).exec(); });
    liBtn = button(tools, "雷达惯性…", "liSolve");
    connect(liBtn, &QPushButton::clicked, this, [this] { LiWorkspace(this).exec(); });
    lcBtn = button(tools, "静态外参…", "lcSolve");
    connect(lcBtn, &QPushButton::clicked, this, [this] { LcWorkspace(this).exec(); });
    cloudBtn = button(tools, "点云查看…", "cloudReview");
    connect(cloudBtn, &QPushButton::clicked, this, [this] { CloudViewer(this).exec(); });
    canvas = new Canvas;
    connect(button(tools, "适应"), &QPushButton::clicked, canvas, &Canvas::fit);
    for (int d : {-1, 1})
        connect(button(tools, d < 0 ? "上一项" : "下一项"), &QPushButton::clicked, this, [this, d] {
            int n = list->currentRow() + d;
            if (n >= 0 && n < list->count())
                list->setCurrentRow(n);
        });
    content->addWidget(canvas, 1);
    auto center = new QVBoxLayout(canvas->viewport());
    empty = new QLabel;
    empty->setAlignment(Qt::AlignCenter);
    empty->setWordWrap(true);
    empty->setStyleSheet("background:transparent;color:#91abc4;font-size:15px");
    center->addWidget(empty, 0, Qt::AlignCenter);
    columns->addWidget(middle);
    details = readout();
    columns->addWidget(details);
    evidence = new QTabWidget;
    diagnostics = readout();
    issues = readout();
    evidence->addTab(diagnostics, "数据检查");
    evidence->addTab(issues, "跳过与冲突");
    vertical->addWidget(evidence);
    columns->setSizes({260, 770, 320});
    vertical->setSizes({580, 180});
    state = new QLabel;
    state->setStyleSheet("color:#90a9c2;padding:3px 10px");
    state->setTextFormat(Qt::PlainText);
    root->addWidget(state);
    connect(navigation, &QButtonGroup::idClicked, this, &MainWindow::selectPage);
    connect(subnav, &QButtonGroup::idClicked, this, [this] { selectPage(3); });
    connect(list, &QListWidget::currentRowChanged, this, &MainWindow::preview);
    connect(search, &QLineEdit::textChanged, this, &MainWindow::browse);
    QSettings s("CalibStudio", QCoreApplication::applicationName());
    restoreGeometry(s.value("shell/geometry").toByteArray());
    vertical->restoreState(s.value("shell/vertical").toByteArray());
    columns->restoreState(s.value("shell/columns").toByteArray());
    subnav->button(qBound(0, s.value("shell/lvi").toInt(), 3))->setChecked(true);
    mono->refreshed = [this] { refresh(); };
    selectPage(qBound(0, s.value("shell/page").toInt(), 3));
}
MainWindow::~MainWindow() {
    mono->refreshed = {};
    QSettings s("CalibStudio", QCoreApplication::applicationName());
    s.setValue("shell/geometry", saveGeometry());
    s.setValue("shell/vertical", vertical->saveState());
    s.setValue("shell/columns", columns->saveState());
    s.setValue("shell/page", navigation->checkedId());
    s.setValue("shell/lvi", subnav->checkedId());
}

void MainWindow::selectPage(int id) {
    navigation->button(id)->setChecked(true);
    pages->setCurrentIndex(id ? 1 : 0);
    lvi->setVisible(id == 3);
    rigBtn->setVisible(id == 1);
    viBtn->setVisible(id == 2);
    lagBtn->setVisible(id == 2);
    timingBtn->setVisible(id >= 2);
    planeBtn->setVisible(id == 3 && subnav->checkedId() == 0);
    lcBtn->setVisible(id == 3 && subnav->checkedId() == 0);
    jointBtn->setVisible(id == 3 && subnav->checkedId() >= 2);
    liBtn->setVisible(id == 3 && subnav->checkedId() == 1);
    cloudBtn->setVisible(id == 3);
    refresh();
    if (!id)
        mono->canvas->fit();
}
void MainWindow::refresh() {
    bool free = !mono->busy;
    rigBtn->setEnabled(free);
    viBtn->setEnabled(free);
    for (auto b : {liBtn, planeBtn, lcBtn, jointBtn})
        b->setEnabled(free);
    lagBtn->setEnabled(free);
    timingBtn->setEnabled(free);
    cloudBtn->setEnabled(free);
    for (auto b : {create, load, mono->openBtn, mono->saveBtn, mono->projectMenu})
        b->setEnabled(free);
    dropZone->setVisible(mono->request.frames.empty());
    int count = 0;
    if (mono->catalog.contains("files"))
        for (auto &r : mono->catalog.at("files"))
            if (r.contains("profile") && r.value("problem", "") == "")
                count++;
    profiles->setText(QString("内参档案  %1").arg(count));
    profiles->setEnabled(free && count);
    profiles->setToolTip(count ? "查看参数或载入辅助初值" : "从导入数据添加已有内参");
    auto channel =
        QString::fromStdString(mono->catalog.is_object() ? mono->catalog.value("active_channel", "") : "");
    auto &path = mono->projectFile;
    QString label = path.empty() ? (mono->request.frames.empty() ? "空工作区" : "本地工作区")
                                 : QString::fromStdString(path.parent_path().filename().u8string());
    state->setText(QString("%1     /     %2     ·     %3     ·     %4")
                       .arg(label, channel.isEmpty() ? "未指定通道" : channel,
                            mono->request.frames.empty() ? "未选中图像"
                                                         : QString("%1 张   %2 × %3 px")
                                                               .arg(mono->request.frames.size())
                                                               .arg(mono->request.w)
                                                               .arg(mono->request.h),
                            !free                          ? "单目任务运行中"
                            : navigation->checkedId() == 1 ? "多目外参   /   打开同步组与板姿态进入双目求解"
                            : pages->currentIndex()        ? "数据检查模式   /   本模块求解器尚未接入"
                                                           : "单目工作台"));
    if (!pages->currentIndex())
        return;
    int module = navigation->checkedId() == 3 ? 2 + subnav->checkedId() : navigation->checkedId() - 1;
    static const QStringList stats = {"可达相机数|有效边|唯一同步组|独立环数|留出预测 P95",
                                      "共同时间|估计偏移|各轴激励|陀螺残差|留出像素误差",
                                      "有效姿态数|法向秩|平面距离|边界误差|留出误差",
                                      "逐点时刻有效率|激励|时差|点面 P95|去畸变前后厚度",
                                      "各模态有效段|相机误差|雷达误差|惯性残差|复核状态",
                                      "独立序列|像素偏差|点面残差|惯性残差|复核状态"};
    auto titles = stats.at(module).split('|');
    for (int i = 0; i < 5; i++) {
        metrics[i]->setText(titles[i] + "\n—");
        metrics[i]->setToolTip("尚无测量，点击检查输入要求");
    }
    static const QStringList need = {"至少两路相机、匹配的内参和可靠同步组",
                                     "带曝光时间的图像、同一时钟下的惯导数据及各轴运动",
                                     "相机内参、同姿态点云和图像",
                                     "逐点时间、原始扫描、惯性数据及机身运动",
                                     "相机、雷达与惯性数据，已确认的时钟和上游外参",
                                     "隔离的独立采集、冻结的参数版本与验证基准"};
    QSet<QString> channels;
    QStringList problems;
    if (mono->catalog.contains("files"))
        for (auto &r : mono->catalog.at("files")) {
            if (r.at("problem") != "")
                problems << str(r.at("path")) + "    /    " + str(r.at("problem"));
            else if (r.at("kind") == "image")
                channels.insert(str(r.at("channel")));
        }
    diagnostics->setPlainText(
        QString("已识别图像通道    %1      已导入内参    %2 份      跳过    %3 个文件\n所需输入    "
                "%4\n当前仅检查数据。尚无经核验的同步组、传感器时钟或跨传感器标定结果。")
            .arg(channels.isEmpty() ? "—" : channels.values().join(" / "))
            .arg(count)
            .arg(problems.size())
            .arg(need.at(module)));
    issues->setPlainText(problems.join("\n"));
    browse();
}
void MainWindow::browse() {
    QString last = list->currentItem() ? list->currentItem()->toolTip() : "";
    QSignalBlocker guard(list);
    list->clear();
    int selected = 0;
    if (mono->catalog.contains("files")) {
        int index = 0;
        for (auto &r : mono->catalog.at("files")) {
            QString path = str(r.at("path")), issue = str(r.at("problem"));
            QString text = str(r.at("channel")) + "   /   " + QFileInfo(path).fileName() + "\n" +
                           (issue.isEmpty() ? describeSize(r) + "    " + str(r.at("encoding")) : issue);
            if ((path + text).contains(search->text(), Qt::CaseInsensitive)) {
                if (path == last)
                    selected = list->count();
                auto item = new QListWidgetItem(text, list);
                item->setData(Qt::UserRole, index);
                item->setToolTip(path);
                if (!issue.isEmpty())
                    item->setForeground(QColor("#f5be70"));
            }
            ++index;
        }
    }
    if (list->count())
        list->setCurrentRow(selected);
    preview();
}
void MainWindow::preview() {
    canvas->sc.clear();
    canvas->base = {};
    details->clear();
    empty->show();
    empty->setText(search->text().isEmpty() ? "拖放文件或点击「导入数据」\n\n导入后可逐项检查图像和来源"
                                            : "没有匹配项");
    if (!list->currentItem())
        return;
    auto &row = mono->catalog.at("files").at(list->currentItem()->data(Qt::UserRole).toInt());
    auto field = [&](const char *key) {
        if (!row.contains(key) || row.at(key).is_null() || row.at(key) == "")
            return QString("—");
        const auto &v = row.at(key);
        return v.is_string() ? str(v) : QString::fromStdString(v.dump());
    };
    QStringList lines = {"来源    /    " + field("channel"),
                         "",
                         QFileInfo(field("path")).fileName(),
                         "尺寸       " + describeSize(row) + " px",
                         "编码       " + field("encoding"),
                         "大小       " + field("bytes") + " B",
                         "",
                         "序列号    " + field("serial"),
                         "安装位    " + field("mount"),
                         "触发 ID    " + field("trigger_id"),
                         "采集时刻 (ns)    " + field("stamp_ns"),
                         "曝光时间 (ns)    " + field("exposure_ns")};
    if (row.contains("video"))
        lines << "" << "视频序号    " + field("sequence") << "展示时间 (s)    " + field("pts_seconds")
              << "PTS    " + field("pts") << "时间基    " + field("time_base") << field("video");
    if (row.contains("profile"))
        lines << "" << "内参档案" << QString::fromStdString(row.at("profile").dump(2));
    lines << "" << "原始路径" << field("path") << "" << "SHA-256" << field("hash");
    details->setPlainText(lines.join("\n"));
    if (row.at("problem") != "") {
        empty->setText("已跳过   /   " + str(row.at("problem")));
        return;
    }
    if (row.at("kind") != "image") {
        empty->setText("请在右栏查看来源与参数");
        return;
    }
    try {
        auto raw = bytes(fs::u8path(row.at("path").get<string>()));
        if (digest(raw) != row.at("hash"))
            throw std::runtime_error("hash");
        auto m = cv::imdecode(cv::Mat(1, int(raw.size()), CV_8U, raw.data()),
                              cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
        if (m.empty())
            throw std::runtime_error("image");
        canvas->base =
            QPixmap::fromImage(QImage(m.data, m.cols, m.rows, m.step, QImage::Format_BGR888).copy());
        canvas->sc.setSceneRect(canvas->base.rect());
        canvas->fit();
        canvas->viewport()->update();
        empty->hide();
    } catch (const std::exception &) {
        empty->setText("来源已变化或无法解码，请重新导入");
    }
}
void MainWindow::importData(QStringList paths) {
    if (mono->busy)
        return;
    ImportWizard wizard(this, paths, mono->request.board);
    if (wizard.exec() != QDialog::Accepted)
        return;
    if (wizard.input.frames.empty()) {
        if (!mono->catalog.contains("files"))
            mono->catalog = std::move(wizard.catalog);
        else
            for (auto &row : wizard.catalog.at("files"))
                mono->catalog["files"].push_back(std::move(row));
        refresh();
    } else {
        search->clear();
        mono->replaceInput(std::move(wizard.input), std::move(wizard.catalog));
    }
}
void MainWindow::dragEnterEvent(QDragEnterEvent *e) {
    if (!mono->busy && !localSources(e->mimeData()).isEmpty())
        e->acceptProposedAction();
}
void MainWindow::dropEvent(QDropEvent *e) {
    auto paths = localSources(e->mimeData());
    if (mono->busy || paths.isEmpty())
        return;
    e->acceptProposedAction();
    QTimer::singleShot(0, this, [this, paths] { importData(paths); });
}

void MainWindow::showProfiles() {
    QDialog dlg(this);
    dlg.setWindowTitle("已有内参   /   辅助初值");
    dlg.resize(660, 520);
    auto layout = new QVBoxLayout(&dlg);
    auto choice = new QComboBox;
    auto text = readout();
    auto check = new QCheckBox("已核对设备、安装位、镜头、裁剪、对焦、变焦及机内校正");
    auto apply = new QPushButton("载入辅助初值");
    auto &files = mono->catalog.at("files");
    for (int i = 0; i < int(files.size()); i++) {
        auto &r = files.at(i);
        if (r.contains("profile") && r.at("problem") == "")
            choice->addItem(str(r.at("channel")) + "   /   " + str(r.at("encoding")) + "   /   " +
                                describeSize(r) + "   /   " + QFileInfo(str(r.at("path"))).fileName(),
                            i);
    }
    layout->addWidget(choice);
    layout->addWidget(text, 1);
    layout->addWidget(check);
    layout->addWidget(apply);
    connect(choice, &QComboBox::currentIndexChanged, &dlg, [&] {
        if (choice->currentIndex() < 0)
            return;
        check->setChecked(false);
        auto &r = files.at(choice->currentData().toInt());
        bool ok = r.at("channel") == mono->catalog.at("active_channel") &&
                  r.at("size") == J::array({mono->request.w, mono->request.h}) &&
                  !mono->request.frames.empty();
        for (auto &photo : files)
            if (photo.at("kind") == "image" && photo.at("problem") == "" &&
                photo.at("channel") == r.at("channel") && photo.at("size") == r.at("size"))
                for (auto key : {"serial", "mount"})
                    if (!photo.value(key, "").empty() && !r.value(key, "").empty() &&
                        photo.at(key) != r.at(key))
                        ok = false;
        check->setEnabled(ok);
        text->setPlainText((ok ? QString("仅填入初始列，不会替换本次标定结果。")
                               : QString("缺少匹配的照片通道、尺寸或设备信息。")) +
                           "\n\n" + QString::fromStdString(r.dump(2)));
    });
    apply->setEnabled(false);
    connect(check, &QCheckBox::toggled, apply, &QPushButton::setEnabled);
    connect(apply, &QPushButton::clicked, &dlg, [&] {
        mono->guard([&] {
            auto &p = files.at(choice->currentData().toInt()).at("profile");
            auto c = camera(p.at("model"), p.at("parameters"));
            selectPage(0);
            mono->model->setCurrentIndex(c.m);
            mono->advanced->setChecked(true);
            for (int i = 0; i < mono->params->rowCount(); i++)
                mono->params->item(i, 1)->setText(QString::number(c.a.at(i), 'g', 17));
            mono->note->setText("已有内参 · 仅作为辅助初值");
            dlg.accept();
        });
    });
    choice->setCurrentIndex(-1);
    choice->setCurrentIndex(0);
    dlg.exec();
}
} // namespace studio
