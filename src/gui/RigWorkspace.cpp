#include "RigWorkspace.hpp"
#include "app/RigPreparation.hpp"
#include "rig/PairSolver.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString str(const J &v) {
    return QString::fromStdString(v.get<string>());
}
QString number(const J &v) {
    return QString::number(v.get<double>(), 'f', 3);
}
struct RunResult {
    J data;
    QString error;
};
} // namespace
RigWorkspace::RigWorkspace(QWidget *parent, const QString &folder)
    : QDialog(parent), root(fs::u8path(folder.toStdString())), rig(readRig(root)),
      review(rig.at("association") == "dataset_pair") {
    setWindowTitle("多目外参   /   双目求解与导出");
    resize(1240, 760);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(18, 16, 18, 16);
    layout->setSpacing(12);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("双目外参");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    if (!review)
        bar->addWidget(new QLabel("复测基线"));
    baseline = new QDoubleSpinBox;
    baseline->setDecimals(3);
    baseline->setRange(0, 1e6);
    baseline->setSuffix(" mm");
    baseline->setSpecialValueText("未实测");
    baseline->setVisible(!review);
    bar->addWidget(baseline);
    solve = new QPushButton(review ? "运行图集复现" : "联合求解");
    swap = new QPushButton("交换方向");
    output = new QPushButton("导出双向结果…");
    solve->setObjectName("solvePair");
    swap->setObjectName("swapPair");
    output->setObjectName("exportPair");
    solve->setStyleSheet("background:#16675f;color:white;padding:8px 16px;border-radius:4px");
    for (auto b : {solve, swap, output})
        bar->addWidget(b);
    output->setEnabled(false);
    swap->setEnabled(false);
    notice = new QLabel(
        review ? "图集复现   /   时间同步未知，基线按标称格长估算。仅供算法复查，不能用于安装验收。"
               : "使用已测量的标定板与锁定内参。基线复测值仅用于比较，不参与求解。");
    notice->setStyleSheet("color:#ffcb86;background:#372e29;padding:9px;border-radius:4px");
    layout->addWidget(notice);
    direction = new QLabel("选择求解，查看两个方向的独立预测");
    direction->setObjectName("direction");
    direction->setTextFormat(Qt::PlainText);
    direction->setStyleSheet("font-size:17px;font-weight:600;color:#70e7cf");
    layout->addWidget(direction);
    stats = new QLabel("等待求解");
    stats->setTextFormat(Qt::PlainText);
    stats->setWordWrap(true);
    stats->setStyleSheet("background:#173442;color:#bfedec;padding:10px;border-radius:4px");
    layout->addWidget(stats);
    auto body = new QHBoxLayout;
    layout->addLayout(body, 1);
    auto left = new QVBoxLayout;
    body->addLayout(left, 2);
    left->addWidget(new QLabel("留出组    /    仅源相机参与姿态估计"));
    rows = new QTableWidget(0, 3);
    rows->setObjectName("evaluation");
    rows->setHorizontalHeaderLabels({"源帧", "目标帧", "RMS (px)"});
    rows->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    rows->verticalHeader()->hide();
    rows->setSelectionBehavior(QAbstractItemView::SelectRows);
    rows->setSelectionMode(QAbstractItemView::SingleSelection);
    rows->setEditTriggers(QAbstractItemView::NoEditTriggers);
    rows->setAlternatingRowColors(true);
    rows->setStyleSheet(
        "QTableWidget{gridline-color:#25394d;selection-background-color:#225e60;selection-color:white}");
    left->addWidget(rows, 1);
    left->addWidget(new QLabel("源坐标 → 目标坐标    /    平移单位 m"));
    matrix = new QPlainTextEdit;
    matrix->setReadOnly(true);
    matrix->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    matrix->setFixedHeight(122);
    left->addWidget(matrix);
    auto right = new QVBoxLayout;
    body->addLayout(right, 4);
    image = new QLabel("目标图像");
    image->setObjectName("pairImage");
    image->setTextFormat(Qt::PlainText);
    right->addWidget(image);
    canvas = new Canvas;
    right->addWidget(canvas, 1);
    right->addWidget(
        new QLabel("绿色圆圈为观测点，橙色线段从观测点指向预测位置，长度放大 10 倍。滚轮缩放，双击复位。"));
    connect(rows, &QTableWidget::currentCellChanged, this, [this] { preview(); });
    connect(solve, &QPushButton::clicked, this, [this] { run(); });
    connect(swap, &QPushButton::clicked, this, [this] {
        side = 1 - side;
        updateDirection();
    });
    connect(output, &QPushButton::clicked, this, [this] {
        auto name = QFileDialog::getSaveFileName(
            this, "输入新目录名，保存 pair.json",
            QString::fromStdString((root.parent_path() / "pair-export").u8string()));
        if (name.isEmpty())
            return;
        try {
            save(name);
            QMessageBox::information(this, "导出完成", name + "/pair.json");
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "导出失败", QString::fromUtf8(e.what()));
        }
    });
    connect(baseline, &QDoubleSpinBox::valueChanged, this, [this](double mm) {
        if (result.is_null())
            return;
        result["measured_baseline_mm"] = mm ? J(mm) : J(nullptr);
        result["baseline_delta_mm"] = mm ? J(result.at("baseline_mm").get<double>() - mm) : J(nullptr);
        updateDirection();
    });
    connect(this, &QDialog::finished, this, [this] {
        if (job)
            job->cancel = true;
    });
    if (review && !rig.at("manifest").at("frames").at(0).contains("review_partition")) {
        solve->setEnabled(false);
        stats->setText("此清单仅检查配对。需另行隔离内参训练与留出图像，并在采集清单声明 review_partition。");
    }
}
void RigWorkspace::save(const QString &directory) {
    Job publishing;
    exportPair(result, fs::u8path(directory.toStdString()), publishing);
}
void RigWorkspace::run() {
    if (job) {
        job->cancel = true;
        return;
    }
    job = std::make_shared<Job>();
    baseline->setEnabled(false);
    output->setEnabled(false);
    swap->setEnabled(false);
    solve->setText("取消");
    stats->setText("正在优化外参与各组姿态…");
    auto watcher = new QFutureWatcher<RunResult>(this);
    connect(watcher, &QFutureWatcher<RunResult>::finished, this, [this, watcher] {
        auto run = watcher->result();
        watcher->deleteLater();
        job.reset();
        baseline->setEnabled(true);
        solve->setText(review ? "运行图集复现" : "联合求解");
        if (!run.error.isEmpty()) {
            stats->setText(run.error);
            rows->setRowCount(0);
            matrix->clear();
            result = nullptr;
            direction->setText("未获得结果");
            return;
        }
        result = std::move(run.data);
        output->setEnabled(true);
        swap->setEnabled(true);
        updateDirection();
    });
    watcher->setFuture(QtConcurrent::run([data = rig, token = job, mode = review, mm = baseline->value()] {
        try {
            return RunResult{solvePair(data, mode, mm, *token), {}};
        } catch (const Cancelled &) {
            return RunResult{nullptr, "已取消"};
        } catch (const std::exception &e) {
            return RunResult{nullptr, QString::fromUtf8(e.what())};
        }
    }));
}
void RigWorkspace::updateDirection() {
    auto &d = result.at("directions").at(side);
    auto &p = d.at("prediction");
    auto &profiles = result.at("profiles");
    auto name = [&](string key) {
        auto id = str(d.at(key));
        return id + "  (" + str(profiles.at(id.toStdString()).at("model")) + ")";
    };
    direction->setText(name("from") + "     →     " + name("to"));
    QString line =
        QString("%1基线 %2 mm").arg(review ? "标称尺度下的" : "", number(result.at("baseline_mm")));
    if (!result.at("baseline_delta_mm").is_null())
        line += "    ·    估计减实测 " + number(result.at("baseline_delta_mm")) + " mm";
    stats->setText(line + QString("    ·    拟合 %1 组    ·    排除 %2 组    ·    留出 %3 组 / %4 点    ·    "
                                  "缺失 %5 组    ·    中位数 %6 px    ·    P95 %7 px")
                              .arg(result.at("fit_groups").get<int>())
                              .arg(result.at("excluded").size())
                              .arg(p.at("groups").get<int>())
                              .arg(p.at("points").get<int>())
                              .arg(d.at("missing_groups").size())
                              .arg(number(p.at("median_px")), number(p.at("p95_px"))));
    QStringList lines;
    for (auto &row : d.at("matrix")) {
        QStringList cells;
        for (auto &x : row)
            cells << QString("%1").arg(x.get<double>(), 10, 'f', 6);
        lines << cells.join("  ");
    }
    matrix->setPlainText(lines.join("\n"));
    QSignalBlocker block(rows);
    rows->setRowCount(0);
    for (auto &r : d.at("per_group")) {
        int i = rows->rowCount();
        rows->insertRow(i);
        QStringList fields = {str(r.at("source_frame")), str(r.at("target_frame")), number(r.at("rms_px"))};
        for (int j = 0; j < 3; j++)
            rows->setItem(i, j, new QTableWidgetItem(fields[j]));
    }
    rows->setCurrentCell(0, 0);
    preview();
}
void RigWorkspace::preview() {
    canvas->base = {};
    canvas->viewport()->update();
    image->setText("目标图像");
    int i = rows->currentRow();
    if (i < 0 || result.is_null())
        return;
    auto &d = result.at("directions").at(side);
    auto &r = d.at("per_group").at(i);
    try {
        for (auto &o : rig.at("observations")) {
            if (o.at("sensor_id") != d.at("to") || o.at("frame_id") != r.at("target_frame"))
                continue;
            auto raw = bytes(root / fs::u8path(o.at("path").get<string>()));
            if (raw.empty() || digest(raw) != o.at("image_sha256") ||
                !canvas->base.loadFromData(reinterpret_cast<const uchar *>(raw.data()), int(raw.size())))
                throw std::runtime_error("原图缺失、无法解码或指纹不符");
            QPainter painter(&canvas->base);
            painter.setRenderHint(QPainter::Antialiasing);
            auto point = [](const J &p) { return QPointF(p.at(0).get<double>(), p.at(1).get<double>()); };
            for (auto &pixel : r.at("pixels")) {
                auto start = point(pixel.at("observed")), end = point(pixel.at("predicted"));
                painter.setPen(QPen(QColor("#ffb555"), 3));
                painter.drawLine(start, start + 10 * (end - start));
                painter.setPen(QPen(QColor("#21ffcf"), 2));
                painter.drawEllipse(start, 4, 4);
            }
            painter.end();
            canvas->sc.setSceneRect(canvas->base.rect());
            canvas->fit();
            image->setText("目标帧  " + str(r.at("target_frame")) + "    /    RMS  " +
                           number(r.at("rms_px")) + " px");
            return;
        }
    } catch (const std::exception &e) {
        image->setText(QString::fromUtf8(e.what()));
    }
}
} // namespace studio
