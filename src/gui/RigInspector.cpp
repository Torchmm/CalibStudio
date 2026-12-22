#include "RigInspector.hpp"
#include "RigWorkspace.hpp"
#include "RigGraph.hpp"
#include "app/RigPreparation.hpp"
#include "rig/GroupBuilder.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString text(const J &s) {
    return QString::fromStdString(s.get<string>());
}
fs::path pathOf(const QString &s) {
    return fs::u8path(s.toStdString());
}
QString description(const J &obs) {
    auto reason = text(obs.at("reason"));
    if (reason == "unverified_grid_orientation")
        return "棋盘方向未确认，仅显示局部姿态";
    if (reason == "incomplete_pattern")
        return "棋盘不完整，未求姿态";
    if (reason == "ambiguous_planar_pose")
        return "平面姿态有多个候选，未选定";
    if (reason == "profile_resolution_mismatch")
        return "内参与图片分辨率不符";
    if (reason == "pose_failed")
        return "姿态求解失败";
    return reason;
}
} // namespace
RigInspector::RigInspector(QWidget *parent) : QDialog(parent) {
    setWindowTitle("多目外参   /   同步组与板姿态");
    resize(1260, 760);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(16, 14, 16, 14);
    layout->setSpacing(10);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("同步组与板姿态");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    auto open = new QPushButton("打开采集清单并预检…");
    auto load = new QPushButton("打开已有结果…");
    compute = new QPushButton("检测并求姿态…");
    compute->setEnabled(false);
    compute->setObjectName("primary");
    reuse = new QCheckBox("复用上次观测");
    reuse->setEnabled(false);
    for (auto b : {open, load})
        bar->addWidget(b);
    bar->addWidget(reuse);
    bar->addWidget(compute);
    pair = new QPushButton("双目求解与导出…");
    pair->setEnabled(false);
    bar->addWidget(pair);
    graph = new QPushButton("共视图…");
    graph->setEnabled(false);
    bar->addWidget(graph);
    connect(graph, &QPushButton::clicked, this, [this] {
        try {
            RigGraph(this, folder).exec();
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "共视图不可用", QString::fromUtf8(e.what()));
        }
    });
    connect(pair, &QPushButton::clicked, this, [this] {
        try {
            RigWorkspace(this, folder).exec();
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "读取失败", QString::fromUtf8(e.what()));
        }
    });
    status = new QLabel("选择采集清单 JSON 预检匹配关系，或打开 rig.json 复查原图与局部姿态。");
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setStyleSheet("background:#173442;color:#94ecd8;padding:10px;border-radius:5px");
    layout->addWidget(status);
    auto body = new QHBoxLayout;
    layout->addLayout(body, 1);
    auto left = new QVBoxLayout;
    body->addLayout(left, 3);
    table = new QTableWidget(0, 3);
    table->setObjectName("rigTable");
    table->setHorizontalHeaderLabels({"段 / 组", "视图", "跨度 ns"});
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->verticalHeader()->hide();
    table->setAlternatingRowColors(true);
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    table->setColumnWidth(2, 86);
    table->setStyleSheet(
        "QTableWidget{gridline-color:#25394d;selection-background-color:#225e60;selection-color:white}");
    left->addWidget(table, 3);
    left->addWidget(new QLabel("未配对、并列与姿态异常"));
    issues = new QPlainTextEdit;
    issues->setReadOnly(true);
    left->addWidget(issues, 1);
    for (int i = 0; i < 2; ++i) {
        auto col = new QVBoxLayout;
        body->addLayout(col, 5);
        camera[i] = new QComboBox;
        camera[i]->setObjectName("camera" + QString::number(i));
        canvas[i] = new Canvas;
        pose[i] = new QPlainTextEdit;
        pose[i]->setReadOnly(true);
        pose[i]->setObjectName("pose" + QString::number(i));
        col->addWidget(camera[i]);
        col->addWidget(canvas[i], 3);
        col->addWidget(pose[i], 2);
        connect(camera[i], &QComboBox::currentIndexChanged, this, [this, i] { preview(i); });
    }
    layout->addWidget(new QLabel(
        "滚轮缩放原图，双击复位。绿色圆圈标出检测点，橙色标出首点。板姿态仅描述当前帧，尺度取自清单。"));
    connect(table, &QTableWidget::currentCellChanged, this, [this] {
        preview(0);
        preview(1);
    });
    connect(open, &QPushButton::clicked, this, [this] {
        auto file = QFileDialog::getOpenFileName(this, "打开采集清单", manifest, "JSON (*.json)");
        if (file.isEmpty())
            return;
        manifest = file;
        compute->setEnabled(false);
        process(true);
    });
    connect(load, &QPushButton::clicked, this, [this] {
        auto file = QFileDialog::getOpenFileName(this, "复查观测", folder, "观测 (rig.json)");
        if (file.isEmpty())
            return;
        try {
            openRun(QFileInfo(file).absolutePath());
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "读取失败", QString::fromUtf8(e.what()));
        }
    });
    connect(compute, &QPushButton::clicked, this, [this] { process(false); });
}

void RigInspector::process(bool dry) {
    auto input = pathOf(manifest);
    fs::path out, old;
    if (!dry) {
        auto name = QFileDialog::getSaveFileName(this, "输入新的结果目录名",
                                                 QFileInfo(manifest).absolutePath() + "/prepared");
        if (name.isEmpty())
            return;
        out = pathOf(name);
        if (reuse->isChecked())
            old = pathOf(folder);
    }
    Job job;
    QProgressDialog progress("正在检查采集清单…", "取消", 0, 0, this);
    progress.setWindowModality(Qt::WindowModal);
    progress.setMinimumDuration(0);
    job.progress = [&progress](string msg) {
        QMetaObject::invokeMethod(
            &progress, [&progress, msg] { progress.setLabelText(QString::fromStdString(msg)); },
            Qt::QueuedConnection);
    };
    connect(&progress, &QProgressDialog::canceled, this, [&] { job.cancel = true; });
    J next;
    QString error;
    QFutureWatcher<void> watcher;
    QEventLoop loop;
    connect(&watcher, &QFutureWatcher<void>::finished, &loop, &QEventLoop::quit);
    watcher.setFuture(QtConcurrent::run([&] {
        try {
            if (dry) {
                auto cfg = J::parse(bytes(input));
                next = buildGroups(cfg, job);
                next["manifest"] = std::move(cfg);
            } else {
                prepareRig(input, out, old, job);
                next = readRig(out);
            }
        } catch (const Cancelled &) {
            error = "任务已取消";
        } catch (const std::exception &e) {
            error = QString::fromUtf8(e.what());
        }
    }));
    progress.show();
    loop.exec();
    progress.close();
    if (!error.isEmpty()) {
        QMessageBox::warning(this, "未完成", error);
        return;
    }
    data = std::move(next);
    if (!dry)
        folder = QString::fromStdString(out.u8string());
    compute->setEnabled(true);
    compute->setToolTip(manifest);
    display();
}
void RigInspector::openRun(const QString &directory) {
    data = readRig(pathOf(directory));
    folder = directory;
    compute->setEnabled(false);
    display();
}
void RigInspector::focusPair(QString a, QString b, QString id) {
    camera[0]->setCurrentText(a);
    camera[1]->setCurrentText(b);
    for (int i = 0; i < table->rowCount(); i++)
        if (text(data.at("groups").at(i).at("group_id")) == id)
            table->setCurrentCell(i, 0);
}
void RigInspector::display() {
    QSignalBlocker guard(table);
    bool ready = data.contains("summary");
    reuse->setEnabled(!folder.isEmpty());
    reuse->setToolTip(folder);
    auto &groups = data.at("groups");
    auto &sensors = data.at("manifest").at("sensors");
    pair->setEnabled(ready && sensors.size() == 2);
    graph->setEnabled(ready);
    QStringList names, notes;
    for (auto &s : sensors)
        names << text(s);
    for (int i = 0; i < 2; ++i) {
        QSignalBlocker block(camera[i]);
        camera[i]->clear();
        camera[i]->addItems(names);
        camera[i]->setCurrentIndex(i);
    }
    auto method = text(data.at("association"));
    auto label = method == "dataset_pair" ? "数据集配对 · 同步未知"
                 : method == "trigger"    ? "触发序号"
                 : method == "stationary" ? "停稳姿态号"
                                          : "修正时间窗";
    auto info = QString("%1    /    %2    ·    %3 组    ·    %4 帧未配对    ·    %5 处并列")
                    .arg(ready ? "观测结果" : "配对预检", label)
                    .arg(groups.size())
                    .arg(data.at("unmatched").size())
                    .arg(data.at("ambiguous").size());
    if (ready) {
        auto &summary = data.at("summary");
        auto count = [&](const char *key) { return summary.at(key).get<int>(); };
        info += QString("    ·    已选姿态 %1 / %2    ·    可拟合 %3 组    ·    缓存命中 %4")
                    .arg(count("poses"))
                    .arg(count("frames"))
                    .arg(count("eligible_fit_groups"))
                    .arg(count("cache_hits"));
    }
    status->setText(info);
    status->setToolTip(ready ? folder : manifest);
    for (auto &r : data.at("unmatched"))
        notes << text(r.at("sensor_id")) + " / " + text(r.at("frame_id")) + "  " + text(r.at("reason"));
    for (auto &a : data.at("ambiguous")) {
        QStringList options;
        for (auto &tuple : a) {
            QStringList frames;
            for (auto &m : tuple)
                frames << text(m.at("sensor_id")) + "/" + text(m.at("frame_id"));
            options << frames.join(" + ");
        }
        notes << "并列  " + options.join(" 或 ");
    }
    table->setRowCount(0);
    for (auto &g : groups) {
        int i = table->rowCount();
        table->insertRow(i);
        auto key = text(g.at("key"));
        if (key.isEmpty())
            key = QString::number(i + 1);
        auto &members = g.at("members");
        QStringList missing;
        for (auto &s : g.at("missing"))
            missing << text(s);
        QStringList cells = {text(g.at("segment")) + " / " + key,
                             QString("%1 / %2").arg(members.size()).arg(names.size()),
                             g.at("span_ns").is_null() ? "—" : text(g.at("span_ns"))};
        bool warning = !missing.isEmpty();
        if (warning)
            notes << key + "  缺少 " + missing.join(", ");
        if (ready)
            for (auto &m : members) {
                auto &o = data.at("observations").at(m.at("index").get<size_t>());
                if (o.at("selected").is_null()) {
                    notes << text(o.at("frame_id")) + "  " + description(o);
                    warning = true;
                }
            }
        for (int col = 0; col < 3; ++col) {
            auto cell = new QTableWidgetItem(cells[col]);
            if (warning)
                cell->setForeground(QColor("#ffbc74"));
            cell->setToolTip(text(g.at("session")) + " / " + cells[0] + " · " + text(g.at("split")));
            table->setItem(i, col, cell);
        }
    }
    issues->setPlainText(notes.isEmpty() ? "无异常记录" : notes.join("\n"));
    if (table->rowCount())
        table->setCurrentCell(0, 0);
    preview(0);
    preview(1);
}
void RigInspector::preview(int side) {
    auto c = canvas[side];
    c->base = {};
    c->viewport()->update();
    auto p = pose[side];
    p->setPlainText("本组无对应图像");
    int row = table->currentRow();
    if (row < 0)
        return;
    try {
        auto sensor = camera[side]->currentText();
        auto &g = data.at("groups").at(row);
        for (auto &m : g.at("members")) {
            if (text(m.at("sensor_id")) != sensor)
                continue;
            auto title = text(m.at("frame_id")) + "   ·   " + text(g.at("split"));
            if (!m.at("delta_ns").is_null())
                title += "   ·   Δt " + text(m.at("delta_ns")) + " ns";
            if (!data.contains("observations")) {
                p->setPlainText(title + "\n预检仅检查配对，检测后可查看图像。");
                return;
            }
            auto &o = data.at("observations").at(m.at("index").get<size_t>());
            auto &profile = data.at("profiles").at(sensor.toStdString());
            QStringList lines = {title,
                                 text(profile.at("model")) + "   ·   " +
                                     QString::number(o.at("points").size()) + " 个检测点",
                                 description(o)};
            for (size_t k = 0; k < o.at("candidates").size(); k++) {
                auto &fit = o.at("candidates").at(k);
                lines << QString("%1 %2   ·   RMS %3 px   ·   %4 条有效射线")
                             .arg(o.at("selected") == k ? "已选" : "候选")
                             .arg(k + 1)
                             .arg(fit.at("rms_px").get<double>(), 0, 'f', 4)
                             .arg(fit.at("valid_points").get<int>());
                lines << text(o.at("pose_frame")) + "   (m)";
                for (auto &r : fit.at("matrix")) {
                    QStringList values;
                    for (auto &x : r)
                        values << QString::number(x.get<double>(), 'f', 5);
                    lines << values.join("     ");
                }
            }
            p->setPlainText(lines.join("\n"));
            auto raw = bytes(pathOf(folder) / fs::u8path(o.at("path").get<string>()));
            if (raw.empty() || digest(raw) != o.at("image_sha256"))
                throw std::runtime_error("原图缺失或已变化，已停止叠加");
            QImage image = QImage::fromData(reinterpret_cast<const uchar *>(raw.data()), int(raw.size()));
            if (image.isNull())
                throw std::runtime_error("无法解码原图");
            c->base = QPixmap::fromImage(image);
            QPainter painter(&c->base);
            painter.setRenderHint(QPainter::Antialiasing);
            int index = 0;
            for (auto &point : o.at("points")) {
                auto &uv = point.at("uv");
                painter.setPen(QPen(QColor(index++ ? "#12ffd3" : "#ff9238"), 3));
                painter.drawEllipse(QPointF(uv.at(0).get<double>(), uv.at(1).get<double>()), 6, 6);
            }
            painter.end();
            c->sc.setSceneRect(c->base.rect());
            c->fit();
            return;
        }
    } catch (const std::exception &e) {
        p->setPlainText(QString::fromUtf8(e.what()));
    }
}
} // namespace studio
