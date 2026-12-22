#include "ViWorkspace.hpp"
#include "ViReviewer.hpp"
#include "vi/ViSolver.hpp"
#include "export/KalibrIO.hpp"
#include "time/ClockMap.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString number(const J &x, double scale = 1, int precision = 5) {
    return x.is_number() ? QString::number(x.get<double>() * scale, 'g', precision) : QString("—");
}
QString text(const J &x) {
    return QString::fromStdString(x.get<string>());
}
QTableWidget *table(QStringList cols) {
    auto t = new QTableWidget(0, cols.size());
    t->setHorizontalHeaderLabels(cols);
    t->setSelectionBehavior(QTableWidget::SelectRows);
    t->setSelectionMode(QTableWidget::SingleSelection);
    t->setEditTriggers(QTableWidget::NoEditTriggers);
    t->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    t->verticalHeader()->hide();
    t->setShowGrid(false);
    t->setAlternatingRowColors(true);
    t->setStyleSheet("QTableWidget{selection-background-color:#225e60;selection-color:white}");
    return t;
}
void addRow(QTableWidget *t, QStringList labels) {
    int i = t->rowCount();
    t->insertRow(i);
    for (int j = 0; j < labels.size(); j++) {
        auto cell = new QTableWidgetItem(labels[j]);
        cell->setTextAlignment(Qt::AlignCenter);
        cell->setToolTip(labels[j]);
        t->setItem(i, j, cell);
    }
}
struct Response {
    J doc;
    QString error;
};
} // namespace
ViWorkspace::ViWorkspace(QWidget *parent) : QDialog(parent) {
    setWindowTitle("相机–IMU    /    视惯联合标定");
    resize(1100, 700);
    auto layout = new QVBoxLayout(this);
    layout->setSpacing(10);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("视惯联合标定");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    load = new QPushButton("打开采集配置 / 报告…");
    bar->addWidget(load);
    fixed = new QCheckBox("固定参考时差");
    bar->addWidget(fixed);
    offset = new QDoubleSpinBox;
    offset->setRange(-2000, 2000);
    offset->setDecimals(4);
    offset->setSuffix(" ms");
    bar->addWidget(offset);
    bar->addWidget(new QLabel("结点间隔"));
    step = new QSpinBox;
    step->setRange(5, 100);
    step->setValue(20);
    step->setSuffix(" ms");
    bar->addWidget(step);
    solve = new QPushButton("联合求解");
    solve->setObjectName("solveVI");
    bar->addWidget(solve);
    cancel = new QPushButton("取消");
    bar->addWidget(cancel);
    save = new QPushButton("保存结果…");
    bar->addWidget(save);
    summary = new QLabel("固定编码板，移动刚性机架。导入全局快门原图、六轴惯性记录与噪声配置。");
    summary->setStyleSheet("background:#143443;color:#94e4dc;padding:12px");
    summary->setWordWrap(true);
    layout->addWidget(summary);
    layout->addWidget(new QLabel("相机贡献    /    选择相机查看变换方向和杆臂"));
    cameras = table({"相机", "观测来源", "时钟", "δ  (ms)", "训练角点", "有效跨度 (s)", "留出 RMS (px)"});
    cameras->setObjectName("viCameras");
    layout->addWidget(cameras, 2);
    detail = new QLabel;
    detail->setWordWrap(true);
    detail->setTextFormat(Qt::PlainText);
    detail->setTextInteractionFlags(Qt::TextSelectableByMouse);
    detail->setMinimumHeight(78);
    layout->addWidget(detail);
    layout->addWidget(new QLabel("优化过程    /    留出段只拟合支撑帧与惯性观测"));
    steps = table({"阶段", "迭代记录", "初始代价", "最终代价", "耗时 (s)", "停止原因"});
    layout->addWidget(steps, 3);
    status = new QLabel("支持单相机或锁定组内几何的多相机配置。");
    status->setObjectName("viStatus");
    status->setWordWrap(true);
    status->setTextFormat(Qt::PlainText);
    auto footer = new QHBoxLayout;
    layout->addLayout(footer);
    footer->addWidget(status, 1);
    review = new QPushButton("独立复核与试算…");
    footer->addWidget(review);
    connect(review, &QPushButton::clicked, this, [this] {
        try {
            ViReviewer(this, result).exec();
        } catch (const std::exception &e) {
            status->setText(QString::fromUtf8(e.what()));
        }
    });
    for (bool compare : {false, true}) {
        auto b = new QPushButton(compare ? "Kalibr 对照…" : "Kalibr 导出…");
        footer->addWidget(b);
        connect(b, &QPushButton::clicked, this, [this, compare] {
            auto source = QFileDialog::getExistingDirectory(this, "选择已保存的视惯结果目录（含 vi.json）");
            if (source.isEmpty())
                return;
            QString ref;
            if (compare) {
                ref = QFileDialog::getExistingDirectory(this, "选择已导入的 Kalibr 目录（含 external.json）");
                if (ref.isEmpty())
                    return;
            }
            auto dest =
                QFileDialog::getSaveFileName(this, "新目录", compare ? "kalibr-review" : "kalibr-exchange");
            if (dest.isEmpty())
                return;
            try {
                Job task;
                auto src = fs::u8path(source.toStdString()), dst = fs::u8path(dest.toStdString());
                if (!compare) {
                    kalibr::exchange(src, dst, task);
                    status->setText("已生成 exchange.json，使用独立桥的 prepare 命令生成输入包。");
                    return;
                }
                auto d = kalibr::compare(src, fs::u8path(ref.toStdString()), dst, task);
                QStringList rows;
                for (auto &[id, v] : d.at("cameras").items())
                    rows << QString("%1    方向差 %2°    杆臂差 %3 mm    时差差值 %4 ms    最大投影差 %5 px")
                                .arg(QString::fromStdString(id), number(v.at("angle_deg")),
                                     number(v.at("lever_difference_mm")),
                                     number(v.at("native_minus_reference_ms")),
                                     number(v.at("projection_max_px")));
                QMessageBox::information(this, "原生解与 Kalibr 对照", rows.join("\n"));
            } catch (const std::exception &e) {
                status->setText(QString::fromUtf8(e.what()));
            }
        });
    }
    connect(load, &QPushButton::clicked, this, [this] {
        auto f = QFileDialog::getOpenFileName(this, "打开配置或 vi.json", {}, "JSON (*.json)");
        if (!f.isEmpty())
            open(f);
    });
    connect(save, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "新结果目录", "vi-result");
        if (!path.isEmpty())
            saveTo(path);
    });
    connect(fixed, &QCheckBox::toggled, this, [this] { refresh(); });
    connect(solve, &QPushButton::clicked, this, [this] { run(); });
    connect(cancel, &QPushButton::clicked, this, [this] {
        if (token)
            token->cancel = true;
    });
    connect(cameras, &QTableWidget::itemSelectionChanged, this, [this] { inspect(); });
    refresh();
}
ViWorkspace::~ViWorkspace() {
    if (token)
        token->cancel = true;
}
void ViWorkspace::refresh() {
    load->setEnabled(!token);
    cancel->setVisible(bool(token));
    save->setEnabled(!token && !result.empty());
    review->setEnabled(save->isEnabled());
    bool editable = !token && !config.empty();
    solve->setEnabled(editable);
    fixed->setEnabled(editable);
    step->setEnabled(editable);
    offset->setEnabled(editable && fixed->isChecked());
}
void ViWorkspace::open(QString path) {
    if (token)
        return;
    try {
        auto file = fs::u8path(path.toStdString());
        auto raw = bytes(file);
        auto d = J::parse(raw);
        if (d.value("task", "") == "vi_solve" || d.value("task", "") == "rig_vi_solve") {
            if (bytes(file.parent_path() / "vi.sha256") != digest(raw))
                throw std::invalid_argument("视惯结果摘要不匹配");
            config = J();
            result = std::move(d);
            display();
            status->setText("已核对报告摘要   ·   " + path);
        } else {
            auto &vi = d.at("vi");
            auto &cam = d.at("camera");
            if (!cam.at("fixed_board").get<bool>() || !vi.contains("noise"))
                throw std::invalid_argument("需要固定靶与六轴噪声参数");
            base = QFileInfo(path).absolutePath();
            fixed->setChecked(vi.contains("fixed_ms"));
            offset->setValue(vi.value("fixed_ms", 0.));
            step->setValue(vi.value("step_ms", 20));
            result = J();
            views = J();
            steps->setRowCount(0);
            cameras->setRowCount(0);
            detail->clear();
            summary->setText(QString("准备就绪    /    %1    ·    %2    ·    %3")
                                 .arg(QFileInfo(path).fileName(), d.contains("rig") ? "刚性机架" : "单相机",
                                      text(cam.at("profile").at("model"))));
            status->setText("参考时钟为 IMU    ·    t IMU = t 相机 + δ");
            config = std::move(d);
        }
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
    refresh();
}
void ViWorkspace::run() {
    if (token || config.empty())
        return;
    result = J();
    views = J();
    steps->setRowCount(0);
    cameras->setRowCount(0);
    detail->clear();
    auto req = config;
    if (fixed->isChecked())
        req["vi"]["fixed_ms"] = offset->value();
    else
        req["vi"].erase("fixed_ms");
    req["vi"]["step_ms"] = step->value();
    token = std::make_shared<Job>();
    refresh();
    status->setText("从原始图像开始求解…");
    summary->setText("当前求解未完成");
    auto watcher = new QFutureWatcher<Response>(this);
    connect(watcher, &QFutureWatcher<Response>::finished, this, [this, watcher] {
        auto reply = watcher->result();
        watcher->deleteLater();
        token.reset();
        if (!reply.error.isEmpty()) {
            status->setText(reply.error);
            summary->setText("求解未完成");
        } else {
            result = std::move(reply.doc);
            display();
        }
        refresh();
    });
    watcher->setFuture(QtConcurrent::run([req = std::move(req), src = base, job = token] {
        try {
            return Response{vi::solve(req, fs::u8path(src.toStdString()), *job), {}};
        } catch (const Cancelled &) {
            return Response{{}, "已取消"};
        } catch (const std::exception &e) {
            return Response{{}, QString::fromUtf8(e.what())};
        }
    }));
}
void ViWorkspace::saveTo(QString path) {
    if (token || result.empty())
        return;
    try {
        Job job;
        vi::save(result, fs::u8path(path.toStdString()), job);
        status->setText("已保存视惯报告   ·   " + path);
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
}
void ViWorkspace::display() {
    auto &fit = result.at("training"), &hold = result.at("holdout"), &metrics = fit.at("metrics");
    fixed->setChecked(result.at("time_mode") == "fixed");
    offset->setValue(result.at("delta_ms"));
    step->setValue(fit.at("step_ns").get<Ns>() / 1000000);
    summary->setText(QString("%1    /    直接参与 %2 路     ·     参考时差 %3 ms     ·     参考留出 %4 px    "
                             " ·     陀螺 %5 rad/s     ·     加计 %6 m/s²")
                         .arg(result.at("usable").get<bool>() ? "通过内部检查" : "待复核")
                         .arg(result.value("direct_count", 1))
                         .arg(number(result.at("delta_ms")), number(hold.at("rms_px")),
                              number(metrics.at("gyro").at("rms")), number(metrics.at("accel").at("rms"))));
    cameras->setRowCount(0);
    steps->setRowCount(0);
    if (result.contains("cameras"))
        views = result.at("cameras");
    else
        views = {{"camera",
                  {{"source", "reference"},
                   {"T_I_C", result.at("T_I_C")},
                   {"delta_ms", result.at("delta_ms")},
                   {"fit_points", metrics.at("pixels").at("samples")},
                   {"holdout_rms_px", hold.at("rms_px")},
                   {"first_ns", fit.at("first_ns")},
                   {"last_ns", fit.at("last_ns")}}}};
    for (auto it = views.begin(); it != views.end(); ++it) {
        auto &v = it.value();
        auto src = v.at("source");
        auto clock = v.value("clock", "reference");
        auto duration = v.contains("first_ns")
                            ? number((v.at("last_ns").get<Ns>() - v.at("first_ns").get<Ns>()) * 1.e-9)
                            : QString("—");
        addRow(cameras, {QString::fromStdString(it.key()),
                         src == "reference"     ? "参考相机"
                         : src == "raw_corners" ? "原始角点"
                                                : "机架派生",
                         clock == "shared"      ? "共享"
                         : clock == "reference" ? "参考"
                                                : "独立",
                         number(v.at("delta_ms")), number(v.at("fit_points"), 1, 9), duration,
                         number(v.at("holdout_rms_px"))});
    }
    for (auto phase : {&fit, &hold})
        for (auto &s : phase->at("stages")) {
            auto label = s.at("stage");
            auto end = s.at("status");
            addRow(steps, {label == "trajectory" ? "轨迹预热"
                           : label == "spatial"  ? "空间与偏置"
                           : label == "time"     ? "时差精化"
                                                 : "留出支撑",
                           QString::number(s.at("iterations").size()), number(s.at("initial_cost")),
                           number(s.at("final_cost")), number(s.at("seconds")),
                           end == "converged"         ? "收敛"
                           : end == "iteration_limit" ? "迭代上限"
                           : end == "at_bound"        ? "到达边界"
                                                      : text(end)});
        }
    status->setText("状态   " + text(result.at("status")) + "    ·    留出评分 " +
                    number(hold.at("score_points"), 1, 9) +
                    " 个角点    ·    正偏移表示相机时间加 δ 后映射到 IMU");
    cameras->selectRow(0);
    inspect();
}
void ViWorkspace::inspect() {
    auto row = cameras->currentRow();
    if (row < 0 || views.empty() || !cameras->item(row, 0))
        return;
    auto &v = views.at(cameras->item(row, 0)->text().toStdString());
    auto &m = v.at("T_I_C");
    QStringList lines;
    auto why = QString::fromStdString(v.value("reason", ""));
    lines << QString("T_I_C    相机 → IMU        杆臂 (mm)     %1     %2     %3        %4")
                 .arg(number(m[0][3], 1000), number(m[1][3], 1000), number(m[2][3], 1000), why);
    for (int i = 0; i < 3; i++)
        lines << QString("    %1       %2       %3")
                     .arg(number(m[i][0], 1, 8), number(m[i][1], 1, 8), number(m[i][2], 1, 8));
    detail->setText(lines.join("\n"));
}
} // namespace studio
