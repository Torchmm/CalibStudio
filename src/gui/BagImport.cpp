#include "BagImport.hpp"
#include "streams/BridgeReader.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
QString str(const J &x) {
    return QString::fromStdString(x.get<string>());
}
struct Result {
    J doc;
    QString error;
};
} // namespace
BagImport::BagImport(QWidget *parent) : QDialog(parent) {
    setWindowTitle("工程    /    ROS 数据桥");
    resize(1110, 620);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(16, 14, 16, 14);
    layout->setSpacing(10);
    auto header = new QHBoxLayout;
    layout->addLayout(header);
    auto title = new QLabel("ROS 数据桥");
    title->setObjectName("brand");
    header->addWidget(title);
    header->addStretch();
    single = new QPushButton("选择录制文件…");
    directory = new QPushButton("ROS 2 目录…");
    verify = new QPushButton("回读目录…");
    mapping = new QPushButton("载入映射…");
    output = new QPushButton("转换所选话题…");
    cancel = new QPushButton("取消");
    for (auto b : {single, directory, verify, mapping, output, cancel})
        header->addWidget(b);
    status =
        new QLabel("选择 ROS 1 bag 文件或 ROS 2 SQLite3 / MCAP 录制目录。支持按消息记录时刻合并多个文件。");
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setObjectName("bagStatus");
    status->setStyleSheet("background:#153440;color:#93e1d8;padding:10px");
    layout->addWidget(status);
    table = new QTableWidget(0, 6);
    table->setObjectName("bagTopics");
    table->setHorizontalHeaderLabels({"话题", "消息类型", "传感器 ID", "消息数", "记录频率 Hz", "状态"});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table->verticalHeader()->hide();
    table->setAlternatingRowColors(true);
    table->setStyleSheet(
        "QTableWidget{gridline-color:#25394d;selection-background-color:#225e60;selection-color:white}");
    layout->addWidget(table);
    progress = new QProgressBar;
    layout->addWidget(progress);
    auto note = new QLabel(
        "勾选通道，双击传感器 ID "
        "可修改。点时间及扫描状态需在映射文件中声明。缺有效消息头时单独标记记录时刻，不能据此认定硬件同步。");
    note->setWordWrap(true);
    layout->addWidget(note);
    proc = new QProcess(this);
    lock(false);
    connect(single, &QPushButton::clicked, this, [this] {
        auto files =
            QFileDialog::getOpenFileNames(this, "选择同一种格式的录制", {}, "ROS (*.bag *.db3 *.mcap)");
        if (!files.isEmpty())
            scan(files);
    });
    connect(directory, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getExistingDirectory(this, "选择含 metadata.yaml 的 ROS 2 目录");
        if (!path.isEmpty())
            scan({path});
    });
    connect(verify, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getExistingDirectory(this, "选择含 bridge.json 的目录");
        if (!path.isEmpty())
            readback(path);
    });
    connect(mapping, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "载入话题配置", {}, "映射 (*.json)");
        if (path.isEmpty())
            return;
        try {
            auto spec = J::parse(bytes(fs::u8path(path.toStdString()))).at("topics");
            if (!spec.is_object() || spec.empty())
                throw std::invalid_argument("missing topics");
            for (auto &[name, s] : spec.items()) {
                if (!s.at("id").is_string())
                    throw std::invalid_argument("expected sensor id");
                if (std::none_of(topics.begin(), topics.end(),
                                 [&](auto &t) { return t.at("topic") == name && t.at("supported") == true; }))
                    throw std::invalid_argument("unsupported or missing topic: " + name);
            }
            options = spec;
            showTopics();
        } catch (const std::exception &e) {
            status->setText(QString::fromUtf8(e.what()));
        }
    });
    connect(output, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "新的传感器目录");
        if (!path.isEmpty())
            convert(path);
    });
    connect(cancel, &QPushButton::clicked, this, [this] { stop(); });
    connect(proc, &QProcess::errorOccurred, this, [this](QProcess::ProcessError e) {
        if (e == QProcess::FailedToStart) {
            lock(false);
            status->setText("未找到 Python。请配置 CALIB_PYTHON 并安装 bridges/requirements.txt 中的依赖。");
        }
    });
    connect(proc, &QProcess::readyReadStandardError, this, [this] {
        auto bytes = proc->readAllStandardError();
        errors += bytes;
        errors = errors.right(4096);
        for (auto line : bytes.split('\n')) {
            auto record = QJsonDocument::fromJson(line).object();
            if (!record.contains("total"))
                continue;
            progress->setRange(0, record["total"].toInt());
            progress->setValue(record["processed"].toInt());
        }
    });
    connect(proc, &QProcess::finished, this, [this](int code, QProcess::ExitStatus state) {
        errors += proc->readAllStandardError();
        if (code || state != QProcess::NormalExit) {
            lock(false);
            status->setText(QFileInfo::exists(temp.filePath("cancel"))
                                ? "已取消，未发布本次转换"
                                : "数据桥失败   /   " + QString::fromUtf8(errors.right(500)));
            return;
        }
        try {
            auto result = J::parse(proc->readAllStandardOutput().toStdString());
            if (mode == "list") {
                topics = result.at("topics");
                showTopics();
                lock(false);
            } else
                readback(destination);
        } catch (const std::exception &e) {
            lock(false);
            status->setText(QString::fromUtf8(e.what()));
        }
    });
}
BagImport::~BagImport() {
    stop();
    if (proc->state() != QProcess::NotRunning)
        proc->waitForFinished(3000);
}
void BagImport::reject() {
    if (job || proc->state() != QProcess::NotRunning) {
        stop();
        return;
    }
    QDialog::reject();
}
void BagImport::stop() {
    if (job)
        job->cancel = true;
    if (proc->state() != QProcess::NotRunning) {
        QFile f(temp.filePath("cancel"));
        f.open(QIODevice::WriteOnly);
        status->setText("正在取消转换…");
    }
}
void BagImport::lock(bool busy) {
    for (auto b : {single, directory, verify})
        b->setEnabled(!busy);
    for (auto b : {mapping, output})
        b->setEnabled(!busy && !topics.empty());
    table->setEnabled(!busy);
    cancel->setVisible(busy);
    progress->setVisible(busy);
    progress->setRange(0, 0);
}
void BagImport::scan(QStringList paths) {
    inputs = paths;
    topics = J::array();
    options = J::object();
    table->setRowCount(0);
    start("list");
}
void BagImport::showTopics() {
    table->setRowCount(0);
    for (auto &t : topics) {
        int i = table->rowCount();
        table->insertRow(i);
        string topic = t.at("topic");
        bool ok = t.at("supported") && t.at("count") != 0;
        bool present = options.contains(topic);
        QString id = present ? str(options.at(topic).at("id")) : QString("sensor%1").arg(i);
        QStringList row = {str(t.at("topic")),
                           str(t.at("type")),
                           ok ? id : QString("—"),
                           QString::number(t.at("count").get<qint64>()),
                           t.contains("hz") && !t.at("hz").is_null()
                               ? QString::number(t.at("hz").get<double>(), 'f', 3)
                               : QString("—"),
                           ok ? QString("可转换") : QString("不支持或为空")};
        for (int k = 0; k < row.size(); ++k) {
            auto item = new QTableWidgetItem(row[k]);
            item->setToolTip(k == 5 && !ok ? str(t.at("reason")) : row[k]);
            if (!ok || k != 2)
                item->setFlags(item->flags() & ~Qt::ItemIsEditable);
            if (!k) {
                item->setCheckState(ok && (options.empty() || present) ? Qt::Checked : Qt::Unchecked);
                if (!ok)
                    item->setFlags(item->flags() & ~Qt::ItemIsUserCheckable);
            }
            table->setItem(i, k, item);
        }
    }
    status->setText(QString("共 %1 个话题    /    消息数和频率按录制文件统计，转换时保留传感器时刻")
                        .arg(table->rowCount()));
}
void BagImport::convert(QString path) {
    J selected = J::object();
    for (int i = 0; i < table->rowCount(); ++i)
        if (table->item(i, 0)->checkState() == Qt::Checked) {
            auto topic = table->item(i, 0)->text().toStdString();
            auto s = options.value(topic, J::object());
            s["id"] = table->item(i, 2)->text().toStdString();
            selected[topic] = s;
        }
    if (selected.empty()) {
        status->setText("请勾选至少一个非空的可用话题");
        return;
    }
    try {
        writeFile(fs::u8path(temp.filePath("map.json").toStdString()), J{{"topics", selected}}.dump());
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
        return;
    }
    destination = path;
    start("convert");
}
void BagImport::start(QString action) {
    if (!temp.isValid()) {
        status->setText("无法创建临时目录");
        return;
    }
    mode = action;
    auto script = QCoreApplication::applicationDirPath() + "/bridges/bag.py";
    if (!QFileInfo::exists(script)) {
        status->setText("未部署 bridges/bag.py，仍可回读已转换的目录");
        return;
    }
    QStringList args = {"-B", script, action};
    for (auto &p : inputs)
        args << "--input" << p;
    QFile::remove(temp.filePath("cancel"));
    args << "--cancel-file" << temp.filePath("cancel");
    if (mode == "convert")
        args << "--output" << destination << "--config" << temp.filePath("map.json");
    status->setText(mode == "list" ? "扫描录制文件…" : "正在转换所选数据…");
    lock(true);
    errors.clear();
    proc->start(qEnvironmentVariable("CALIB_PYTHON",
#ifdef Q_OS_WIN
                                     "python"
#else
                                     "python3"
#endif
                                     ),
                args);
}
void BagImport::readback(QString path) {
    lock(true);
    status->setText("核对通道、指纹、消息数量与时间…");
    job = std::make_shared<Job>();
    auto watcher = new QFutureWatcher<Result>(this);
    connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher, path] {
        auto result = watcher->result();
        watcher->deleteLater();
        job.reset();
        lock(false);
        if (!result.error.isEmpty()) {
            status->setText("回读未完成    /    " + result.error);
            return;
        }
        auto &d = result.doc;
        int fallbacks = 0;
        for (auto &c : d.at("channels"))
            fallbacks += c.at("record_fallbacks").get<int>();
        status->setText(QString("已核验 %1 条消息    /    %2 个通道    /    %3 条使用记录时刻    /    %4")
                            .arg(d.at("messages").get<qulonglong>())
                            .arg(d.at("channels").size())
                            .arg(fallbacks)
                            .arg(path));
    });
    watcher->setFuture(QtConcurrent::run([token = job, path] {
        try {
            return Result{verifyBridge(fs::u8path(path.toStdString()), *token), {}};
        } catch (const Cancelled &) {
            return Result{{}, "已取消"};
        } catch (const std::exception &e) {
            return Result{{}, QString::fromUtf8(e.what())};
        }
    }));
}
} // namespace studio
