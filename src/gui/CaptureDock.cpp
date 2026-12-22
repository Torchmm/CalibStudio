#include "CaptureDock.hpp"
#include "AcquisitionWizard.hpp"
#include "capture/Recorder.hpp"
namespace studio {
namespace {
QString textOf(const J &x) {
    return QString::fromStdString(x.get<string>());
}
QString pretty(const J &x) {
    return QString::fromStdString(x.dump(2));
}
QString python() {
#ifdef _WIN32
    return qEnvironmentVariable("CALIB_PYTHON", "python");
#else
    return qEnvironmentVariable("CALIB_PYTHON", "python3");
#endif
}
} // namespace
CaptureDock::CaptureDock(QWidget *parent) : QDialog(parent), spec{{"channels", J::array()}} {
    setWindowTitle("多传感器采集");
    resize(1110, 745);
    auto outer = new QVBoxLayout(this);
    auto top = new QHBoxLayout;
    outer->addLayout(top);
    auto title = new QLabel("同步采集与回放");
    title->setObjectName("brand");
    top->addWidget(title);
    top->addStretch();
    auto action = [](QHBoxLayout *row, QString title, QString id) {
        auto b = new QPushButton(title);
        b->setObjectName(id);
        row->addWidget(b);
        return b;
    };
    auto open = action(top, "载入配置…", "captureOpen");
    auto save = action(top, "保存配置…", "captureSave");
    auto verify = action(top, "回读录制…", "captureRead");
    auto recover = action(top, "恢复中断…", "captureRecover");
    setup = new QWidget;
    outer->addWidget(setup);
    auto settings = new QVBoxLayout(setup);
    settings->setContentsMargins(0, 0, 0, 0);
    auto a = new QHBoxLayout;
    settings->addLayout(a);
    task = new QComboBox;
    task->addItems({"mono", "rig", "vi", "lc", "li", "lvi"});
    session = new QLineEdit("session-01");
    session->setObjectName("captureSession");
    source = new QComboBox;
    source->addItems({"USB", "RTSP", "ROS 1", "ROS 2", "D04 回放"});
    available = new QComboBox;
    available->setMinimumWidth(190);
    available->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    a->addWidget(new QLabel("任务"));
    a->addWidget(task);
    a->addWidget(new QLabel("采集段"));
    a->addWidget(session);
    a->addWidget(source);
    auto scan = action(a, "发现设备", "captureDiscover");
    a->addWidget(available, 2);
    auto b = new QHBoxLayout;
    settings->addLayout(b);
    channelId = new QLineEdit("cam0");
    clock = new QLineEdit("host");
    b->addWidget(new QLabel("通道"));
    b->addWidget(channelId);
    b->addWidget(new QLabel("时钟域"));
    b->addWidget(clock);
    auto controlBox = new QComboBox;
    auto pages = new QStackedWidget;
    for (QString name :
         {"width", "height", "fps", "exposure", "gain", "focus", "trigger", "auto_exposure", "auto_focus"}) {
        auto value = new QDoubleSpinBox;
        value->setRange(-100001, 100000);
        value->setSpecialValueText("保持设备值");
        value->setValue(value->minimum());
        value->setKeyboardTracking(false);
        controls[name] = value;
        controlBox->addItem(name);
        pages->addWidget(value);
    }
    b->addWidget(controlBox);
    b->addWidget(pages);
    connect(controlBox, &QComboBox::currentIndexChanged, pages, &QStackedWidget::setCurrentIndex);
    auto addButton = action(b, "加入通道", "captureAdd");
    auto remove = action(b, "移除所选", "captureRemove");
    auto split = new QSplitter;
    auto left = new QWidget;
    auto stack = new QVBoxLayout(left);
    stack->setContentsMargins(0, 0, 0, 0);
    table = new QTableWidget(0, 5);
    table->setObjectName("captureChannels");
    table->setHorizontalHeaderLabels({"通道", "来源", "时钟域", "已接收", "状态"});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->verticalHeader()->hide();
    stack->addWidget(table, 3);
    properties = new QPlainTextEdit;
    properties->setReadOnly(true);
    stack->addWidget(properties, 2);
    split->addWidget(left);
    auto right = new QWidget;
    auto panel = new QVBoxLayout(right);
    panel->setContentsMargins(0, 0, 0, 0);
    display = new QLabel("选择通道后启动预览");
    display->setObjectName("captureFrame");
    display->setStyleSheet("background:#08131f;color:#8da5bf");
    display->setAlignment(Qt::AlignCenter);
    display->setMinimumSize(315, 210);
    display->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    panel->addWidget(display, 1);
    detail = new QLabel("尚无时间戳");
    detail->setWordWrap(true);
    detail->setTextFormat(Qt::PlainText);
    panel->addWidget(detail);
    split->addWidget(right);
    split->setSizes({460, 615});
    outer->addWidget(split, 1);
    wizard = new AcquisitionWizard(this);
    outer->addWidget(wizard);
    wizard->command = [this](QByteArray cmd) {
        if (busy())
            proc->write(cmd);
    };
    auto note =
        new QLabel("主机接收与设备时间分别保留。RTSP 解码时间不代表曝光。未验证硬同步。暂停和掉线会分段。");
    note->setWordWrap(true);
    note->setStyleSheet("padding:9px;background:#153344;color:#9ce2d6");
    outer->addWidget(note);
    auto bar = new QHBoxLayout;
    outer->addLayout(bar);
    status = new QLabel("先选择来源并绑定设备，或载入多通道配置。");
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setObjectName("captureStatus");
    bar->addWidget(status, 1);
    preview = action(bar, "仅预览", "capturePreview");
    record = action(bar, "开始录制…", "captureRecord");
    pause = action(bar, "暂停", "capturePause");
    stop = action(bar, "停止", "captureStop");
    proc = new QProcess(this);
    connect(proc, &QProcess::stateChanged, this, [=] {
        for (auto v : {open, save, verify, recover})
            v->setEnabled(!busy());
        refresh();
    });
    connect(proc, &QProcess::readyReadStandardOutput, this, [this] {
        pending += proc->readAllStandardOutput();
        while (pending.contains('\n')) {
            auto n = pending.indexOf('\n');
            auto line = pending.left(n);
            pending.remove(0, n + 1);
            try {
                dispatch(J::parse(line.toStdString()));
            } catch (const std::exception &) {
                status->setText("设备桥输出异常");
            }
        }
    });
    connect(proc, &QProcess::readyReadStandardError, this,
            [this] { errors = (errors + proc->readAllStandardError()).right(2048); });
    connect(proc, &QProcess::errorOccurred, this, [this](QProcess::ProcessError e) {
        if (e == QProcess::FailedToStart)
            status->setText("无法启动采集桥，请检查 CALIB_PYTHON。");
    });
    connect(proc, &QProcess::finished, this, [this](int code, QProcess::ExitStatus es) {
        refresh();
        if (code || es != QProcess::NormalExit) {
            status->setText("采集未完成，请检查通道、驱动或磁盘。可恢复已写入的数据块。");
            if (!errors.isEmpty() && source->currentIndex() != 1)
                status->setToolTip(QString::fromUtf8(errors).right(550));
            return;
        }
        if (discovery) {
            status->setText(QString("发现 %1 个通道").arg(available->count()));
            return;
        }
        if (dest.isEmpty()) {
            status->setText("预览结束，未录制。");
            return;
        }
        try {
            auto r = J::parse(bytes(fs::u8path(dest.toStdString()) / "capture.json"));
            status->setText(QString("已校验 %1 条，%2 块    ·    %3    ·    %4")
                                .arg(r.at("samples").get<int>())
                                .arg(r.at("blocks").get<int>())
                                .arg(r.at("all_present") == true ? "通道齐全" : "缺少通道", dest));
        } catch (...) {
            status->setText("未找到完整录制，请检查中断日志。");
        }
    });
    connect(open, &QPushButton::clicked, this,
            [this] { load(QFileDialog::getOpenFileName(this, "打开采集配置", {}, "JSON (*.json)")); });
    connect(save, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "保存采集配置", "session.json", "JSON (*.json)");
        if (path.isEmpty())
            return;
        spec["session"] = session->text().toStdString();
        spec["task"] = task->currentText().toStdString();
        QSaveFile out(path);
        wizard->apply(spec);
        auto body = QByteArray::fromStdString(spec.dump(2));
        if (!out.open(QIODevice::WriteOnly) || out.write(body) != body.size() || !out.commit())
            status->setText("保存失败");
    });
    auto audit = [this](bool restore) {
        auto src = QFileDialog::getExistingDirectory(this, "选择录制目录");
        if (src.isEmpty())
            return;
        auto target = restore ? QFileDialog::getSaveFileName(this, "恢复到新目录", "recovered") : QString();
        if (restore && target.isEmpty())
            return;
        QStringList args{restore ? "capture-recover" : "capture-read", "--input", src};
        if (restore)
            args << "--output" << target;
        auto reader = new QProcess(this);
        connect(reader, &QProcess::finished, this, [this, reader](int code, QProcess::ExitStatus) {
            auto msg = reader->readAllStandardOutput();
            properties->setPlainText(QString::fromUtf8(code ? reader->readAllStandardError() : msg));
            status->setText(code ? "回读或恢复失败" : "录制块与通道清单一致");
            reader->deleteLater();
        });
        reader->start(QCoreApplication::applicationDirPath() + "/calib_cli", args);
        status->setText("正在核验每个数据块…");
    };
    connect(verify, &QPushButton::clicked, this, [audit] { audit(false); });
    connect(recover, &QPushButton::clicked, this, [audit] { audit(true); });
    connect(scan, &QPushButton::clicked, this, [this] { detect(); });
    connect(source, &QComboBox::currentIndexChanged, this, [this](int i) {
        available->clear();
        available->setEditable(i == 1);
        if (i == 1)
            available->setEditText("CALIB_RTSP_URL");
        clock->setText(i < 2 ? "host" : "device");
    });
    connect(addButton, &QPushButton::clicked, this, [this] { add(); });
    connect(remove, &QPushButton::clicked, this, [this] {
        int i = table->currentRow();
        if (i >= 0) {
            spec["channels"].erase(i);
            render();
        }
    });
    connect(table, &QTableWidget::currentCellChanged, this, [this] { showSelected(); });
    connect(preview, &QPushButton::clicked, this, [this] { start(); });
    connect(record, &QPushButton::clicked, this, [this] {
        auto target = QFileDialog::getSaveFileName(this, "录制到新目录", "capture-" + session->text());
        if (!target.isEmpty())
            start(target);
    });
    connect(pause, &QPushButton::clicked, this, [this] { proc->write(paused ? "resume\n" : "pause\n"); });
    connect(stop, &QPushButton::clicked, this, [this] {
        if (discovery)
            proc->kill();
        else
            proc->write("stop\n");
        status->setText("正在关闭设备并核验数据块…");
    });
    refresh();
}
void CaptureDock::reject() {
    if (busy()) {
        stop->click();
        return;
    }
    QDialog::reject();
}
void CaptureDock::refresh() {
    setup->setEnabled(!busy());
    wizard->active(busy() && !discovery);
    preview->setEnabled(!busy() && !spec.at("channels").empty());
    record->setEnabled(preview->isEnabled());
    pause->setEnabled(busy() && !discovery);
    stop->setEnabled(busy());
    pause->setText(paused ? "继续" : "暂停");
}
void CaptureDock::render() {
    QSignalBlocker block(table);
    auto &channels = spec.at("channels");
    table->setRowCount(int(channels.size()));
    int i = 0;
    for (auto &c : channels) {
        QStringList row{textOf(c.at("id")), textOf(c.at("source")), textOf(c.value("clock", "unknown")), "0",
                        "待启动"};
        for (int k = 0; k < row.size(); k++)
            table->setItem(i, k, new QTableWidgetItem(row[k]));
        i++;
    }
    if (i)
        table->selectRow(0);
    previews.clear();
    readings.clear();
    showSelected();
    refresh();
}
void CaptureDock::showSelected() {
    int i = table->currentRow();
    if (i < 0 || i >= int(spec.at("channels").size())) {
        wizard->selected({});
        properties->clear();
        display->setText("请选择通道");
        return;
    }
    auto id = table->item(i, 0)->text();
    wizard->selected(id);
    if (previews.contains(id))
        display->setPixmap(QPixmap::fromImage(previews[id])
                               .scaled(display->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    else
        display->setText(readings.value(id, "等待数据流"));
    detail->setText(readings.value(id, "尚无时间戳"));
    auto &c = spec.at("channels").at(i);
    properties->setPlainText(pretty(c));
}
void CaptureDock::launch(QStringList args) {
    pending.clear();
    errors.clear();
    paused = false;
    proc->start(python(),
                QStringList{"-B", QCoreApplication::applicationDirPath() + "/bridges/live.py"} + args);
}
void CaptureDock::detect() {
    int i = source->currentIndex();
    available->clear();
    try {
        if (i == 0) {
            for (auto &v : capture::devices().at("devices").get<vector<J>>())
                available->addItem(textOf(v.at("label")) + "  " + textOf(v.at("id")).left(8), pretty(v));
            status->setText(QString("发现 %1 台本地相机").arg(available->count()));
        } else if (i == 1) {
            available->setEditText("CALIB_RTSP_URL");
            status->setText("填写保存流地址的环境变量名。");
        } else if (i == 4) {
            auto path = QFileDialog::getExistingDirectory(this, "选择 D04 转换目录");
            if (path.isEmpty())
                return;
            auto r = J::parse(bytes(fs::u8path(path.toStdString()) / "bridge.json"));
            for (auto &c : r.at("channels")) {
                auto kind = textOf(c.at("kind"));
                c["kind"] = kind == "Imu" ? "imu" : kind.contains("Image") ? "image" : "cloud";
                c["path"] = (path + "/" + textOf(c.at("id"))).toStdString();
                c["source"] = "replay";
                available->addItem(textOf(c.at("topic")), pretty(c));
            }
        } else {
            discovery = true;
            launch({i == 2 ? "ros1" : "ros2"});
        }
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
}
void CaptureDock::add() {
    try {
        J c;
        int i = source->currentIndex();
        if (i == 1) {
            auto env = available->currentText();
            if (!QRegularExpression("^[A-Za-z_][A-Za-z0-9_]*$").match(env).hasMatch())
                throw std::invalid_argument("请输入环境变量名");
            c = {{"source", "rtsp"}, {"url_env", env.toStdString()}, {"kind", "image"}};
        } else {
            if (available->currentIndex() < 0)
                throw std::invalid_argument("请先选择设备或话题");
            c = J::parse(available->currentData().toString().toStdString());
            if (!i)
                c = {{"device_id", c.at("id")},
                     {"serial", c.at("serial")},
                     {"kind", "image"},
                     {"source", "usb"}};
        }
        auto id = channelId->text().trimmed().toStdString();
        for (auto &x : spec.at("channels"))
            if (x.at("id") == id)
                throw std::invalid_argument("通道名称重复");
        c["id"] = id;
        c["clock"] = clock->text().toStdString();
        if (i <= 1)
            for (auto &[name, ctrl] : controls.toStdMap())
                if (ctrl->value() != ctrl->minimum())
                    c["settings"][name.toStdString()] = ctrl->value();
        spec["channels"].push_back(c);
        render();
        channelId->setText(QString("cam%1").arg(table->rowCount()));
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
}
void CaptureDock::load(QString path) {
    if (path.isEmpty() || busy())
        return;
    try {
        auto r = J::parse(bytes(fs::u8path(path.toStdString())));
        if (!r.at("channels").is_array())
            throw std::invalid_argument("通道清单无效");
        for (auto &c : r.at("channels")) {
            for (auto key : {"id", "kind", "source"})
                textOf(c.at(key));
            if (c.contains("clock"))
                textOf(c.at("clock"));
            if (c.at("source") == "replay")
                c["path"] =
                    QFileInfo(QFileInfo(path).dir(), textOf(c.at("path"))).absoluteFilePath().toStdString();
        }
        session->setText(textOf(r.at("session")));
        task->setCurrentText(textOf(r.at("task")));
        wizard->configure(r);
        spec = std::move(r);
        render();
        status->setText(path);
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
}
void CaptureDock::start(QString target) {
    if (busy() || spec.at("channels").empty())
        return;
    spec["task"] = task->currentText().toStdString();
    spec["session"] = session->text().toStdString();
    try {
        wizard->begin(spec, !target.isEmpty());
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
        return;
    }
    dest = target;
    discovery = false;
    if (staged.isOpen())
        staged.close();
    if (!staged.open()) {
        status->setText("无法准备采集配置");
        return;
    }
    staged.resize(0);
    staged.seek(0);
    auto data = QByteArray::fromStdString(spec.dump());
    if (staged.write(data) != data.size() || !staged.flush()) {
        status->setText("无法写入配置");
        return;
    }
    staged.close();
    render();
    QStringList args{dest.isEmpty() ? "preview" : "record", "--interactive", "--config", staged.fileName()};
    if (!dest.isEmpty())
        args << "--output" << dest;
    status->setText(dest.isEmpty() ? "仅预览，不写入样本" : "录制中    " + dest);
    launch(args);
}
void CaptureDock::dispatch(const J &m) {
    if (discovery) {
        for (auto &c : m.at("topics"))
            available->addItem(textOf(c.at("topic")), pretty(c));
        return;
    }
    auto event = textOf(m.at("event"));
    wizard->observe(m);
    if (event == "materializing") {
        pause->setEnabled(false);
        stop->setEnabled(false);
        wizard->active(false);
        status->setText("正在核验并生成可回放数据集…");
        return;
    }
    if (event == "dataset" || event == "mark" || event == "gap")
        return;
    if (event == "pause" || event == "resume") {
        paused = event == "pause";
        status->setText(paused ? "已暂停" : "正在采集");
        refresh();
        return;
    }
    if (event == "closed") {
        for (int i = 0; i < table->rowCount(); i++) {
            table->item(i, 3)->setText(
                QString::number(m.at("counts").at(table->item(i, 0)->text().toStdString()).get<int>()));
            table->item(i, 4)->setText("已停止");
        }
        return;
    }
    auto id = textOf(m.at("id"));
    for (int i = 0; i < table->rowCount(); i++)
        if (table->item(i, 0)->text() == id) {
            table->item(i, 4)->setText(event == "sample" ? "接收中"
                                       : event == "open" ? "已打开"
                                       : event == "drop" ? "丢样"
                                                         : "重连中");
            if (event == "open")
                spec["channels"][i]["readback"] = m.at("properties");
            if (event == "sample") {
                table->item(i, 3)->setText(QString::number(m.at("count").get<int>()));
                if (m.contains("thumbnail"))
                    previews[id] =
                        QImage::fromData(QByteArray::fromBase64(textOf(m.at("thumbnail")).toLatin1()));
                readings[id] =
                    QString("主机 %1 ns    ·    设备 %2")
                        .arg(pretty(m.at("host_ns")),
                             m.at("device_ns").is_null() ? "未知" : pretty(m.at("device_ns")) + " ns");
                if (m.at("axes").is_array())
                    readings[id] += "\n" + pretty(m.at("axes"));
                if (m.contains("bytes"))
                    readings[id] += QString("\n扫描大小  %1 B").arg(m.at("bytes").get<int>());
            }
            if (i == table->currentRow())
                showSelected();
            break;
        }
}
} // namespace studio
