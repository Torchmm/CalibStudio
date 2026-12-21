#include "ImportWizard.hpp"
#include <QtConcurrent/QtConcurrentRun>

namespace studio {
using namespace mono;
QStringList localSources(const QMimeData *mime) {
    QStringList paths;
    for (auto &url : mime->urls())
        if (url.isLocalFile())
            paths << url.toLocalFile();
    return paths;
}
QString describeSize(const J &file) {
    auto &s = file.at("size");
    return s[0] == 0 ? QString("—") : QString("%1 × %2").arg(s[0].get<int>()).arg(s[1].get<int>());
}
namespace {
QString q(const J &x) {
    return QString::fromStdString(x.get<string>());
}
QTableWidget *table(QStringList headers) {
    auto t = new QTableWidget(0, headers.size());
    t->setHorizontalHeaderLabels(headers);
    t->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    t->verticalHeader()->hide();
    t->setSelectionBehavior(QTableView::SelectRows);
    t->setSelectionMode(QTableView::SingleSelection);
    t->setAlternatingRowColors(true);
    return t;
}
void fill(QTableWidget *t, int i, QStringList values, int editable = 100) {
    int col = 0;
    for (auto &text : values) {
        auto item = new QTableWidgetItem(text);
        item->setToolTip(text);
        if (col < editable)
            item->setFlags(item->flags() & ~Qt::ItemIsEditable);
        t->setItem(i, col++, item);
    }
}
QString kind(const J &row) {
    static const QMap<QString, QString> labels = {
        {"image", "图像"}, {"profile", "内参"}, {"video", "视频"}, {"package", "数据包"}};
    return labels.value(q(row.at("kind")), "其他");
}
} // namespace
ImportWizard::ImportWizard(QWidget *parent, const QStringList &paths, BoardSpec b) : QDialog(parent) {
    setWindowTitle("导入数据   /   CalibStudio");
    setAcceptDrops(true);
    resize(930, 690);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(22, 18, 22, 18);
    layout->setSpacing(14);
    title = new QLabel;
    title->setStyleSheet("font-size:15px;font-weight:600");
    layout->addWidget(title);
    pages = new QStackedWidget;
    pages->setObjectName("importSteps");
    layout->addWidget(pages, 1);
    auto step = [this]() {
        auto page = new QWidget;
        pages->addWidget(page);
        auto l = new QVBoxLayout(page);
        l->setContentsMargins(0, 0, 0, 0);
        l->setSpacing(10);
        return l;
    };
    auto first = step();
    auto actions = new QHBoxLayout;
    first->addLayout(actions);
    auto add = [this, actions](QString name, QString filter) {
        auto button = new QPushButton(name);
        actions->addWidget(button);
        connect(button, &QPushButton::clicked, this, [=] {
            if (filter.isEmpty())
                addPaths({QFileDialog::getExistingDirectory(this, name)});
            else
                addPaths(QFileDialog::getOpenFileNames(this, name, {}, filter));
        });
    };
    add("添加照片", "照片 (*.jpg *.jpeg *.png *.bmp *.webp)");
    add("选择文件夹", {});
    add("视频提帧", "视频 (*.mp4 *.mkv *.mov *.avi *.webm)");
    add("已有内参", "内参 (*.json *.yaml *.yml)");
    add("数据包检查", "数据包 (*.bag *.db3 *.mcap *.sbin)");
    auto drop = new QLabel("拖放文件或文件夹到此处\n可混合添加多个来源，原文件保持不变");
    drop->setAlignment(Qt::AlignCenter);
    drop->setStyleSheet(
        "border:1px dashed #347f83;background:#112b37;color:#80ded1;padding:34px;font-size:15px");
    first->addWidget(drop);
    sources = new QListWidget;
    sources->setObjectName("sources");
    sources->setSelectionMode(QListWidget::ExtendedSelection);
    first->addWidget(sources, 1);
    auto remove = new QPushButton("移除选中来源");
    first->addWidget(remove, 0, Qt::AlignRight);
    connect(remove, &QPushButton::clicked, this, [this] {
        qDeleteAll(sources->selectedItems());
        change(0);
    });
    first->addWidget(
        new QLabel("视频需 FFmpeg 与 ffprobe。展示时间不能代替曝光时刻。数据包仅检查桥接能力。"));
    auto second = step();
    auto tools = new QHBoxLayout;
    second->addLayout(tools);
    tools->addWidget(new QLabel("双击修改通道、序列号与安装位   ·   按目录和分辨率分组"));
    tools->addStretch();
    for (bool save : {false, true}) {
        auto btn = new QPushButton(save ? "保存映射模板" : "应用上次模板");
        tools->addWidget(btn);
        connect(btn, &QPushButton::clicked, this, [this, save] {
            QSettings settings("CalibStudio", QCoreApplication::applicationName());
            for (int i = 0; i < mapping->rowCount(); i++) {
                auto key =
                    "map/" + QString::fromStdString(digest(mapping->item(i, 0)->toolTip().toStdString() +
                                                           mapping->item(i, 1)->text().toStdString()));
                for (int c = 3; c <= 5; c++) {
                    auto cell = mapping->item(i, c);
                    auto field = key + "/" + QString::number(c);
                    if (save)
                        settings.setValue(field, cell->text());
                    else
                        cell->setText(settings.value(field, cell->text()).toString());
                }
            }
            notice->setText(save ? "已保存本机映射模板" : "已恢复匹配来源的映射，请核对后继续");
        });
    }
    mapping = table({"来源", "类型 / 尺寸", "文件数", "通道", "序列号", "安装位"});
    mapping->setObjectName("mapping");
    second->addWidget(mapping, 2);
    sample = new QLabel;
    sample->setMinimumHeight(96);
    sample->setAlignment(Qt::AlignCenter);
    second->addWidget(sample);
    details = table({"原始路径", "通道建议", "尺寸 / px", "编码", "字节", "展示时间 / s", "检查结果"});
    details->setObjectName("details");
    details->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Interactive);
    details->setColumnWidth(0, 205);
    second->addWidget(details, 3);
    connect(mapping, &QTableWidget::currentCellChanged, this, [this](int i) { samples(i); });
    auto third = step();
    auto form = new QFormLayout;
    form->setSpacing(16);
    third->addLayout(form);
    active = new QComboBox;
    active->setObjectName("activeChannel");
    motion = new QComboBox;
    motion->addItems({"静态 / 停稳", "动态采集"});
    session = new QLineEdit;
    session->setPlaceholderText("可选，填写采集批次");
    cols = new QSpinBox;
    rows = new QSpinBox;
    mm = new QDoubleSpinBox;
    for (auto box : {cols, rows})
        box->setRange(3, 100);
    mm->setDecimals(4);
    mm->setRange(.0001, 10000);
    cols->setValue(b.cols);
    rows->setValue(b.rows);
    mm->setValue(b.step * 1000);
    form->addRow("单目工作通道", active);
    form->addRow("采集类型", motion);
    form->addRow("采集批次", session);
    form->addRow("棋盘格   /   内角点列数", cols);
    form->addRow("内角点行数", rows);
    form->addRow("方格边长   /   mm", mm);
    third->addWidget(new QLabel("其他通道保留在数据清单中。无触发、曝光和时钟证据时，不建立同步组。"));
    third->addStretch();
    auto fourth = step();
    receipt = new QLabel;
    receipt->setStyleSheet("background:#142739;padding:22px;font-size:15px");
    receipt->setWordWrap(true);
    receipt->setTextFormat(Qt::PlainText);
    fourth->addWidget(receipt);
    fourth->addStretch();
    auto footer = new QHBoxLayout;
    layout->addLayout(footer);
    notice = new QLabel;
    notice->setWordWrap(true);
    notice->setTextFormat(Qt::PlainText);
    footer->addWidget(notice, 1);
    back = new QPushButton("上一步");
    cancel = new QPushButton("取消");
    next = new QPushButton;
    back->setObjectName("back");
    next->setObjectName("primary");
    for (auto btn : {cancel, back, next})
        footer->addWidget(btn);
    connect(cancel, &QPushButton::clicked, this, &ImportWizard::reject);
    connect(back, &QPushButton::clicked, this, [this] { change(pages->currentIndex() - 1); });
    connect(next, &QPushButton::clicked, this, [this] {
        switch (pages->currentIndex()) {
        case 0:
            start(false);
            break;
        case 1:
            map();
            break;
        case 2:
            confirm();
            break;
        case 3:
            start(true);
            break;
        }
    });
    connect(&watcher, &QFutureWatcher<ImportBatch>::finished, this, &ImportWizard::finish);
    next->setDefault(true);
    addPaths(paths);
}

ImportWizard::~ImportWizard() {
    if (token)
        token->cancel = true;
    watcher.waitForFinished();
}
void ImportWizard::reject() {
    if (token) {
        token->cancel = true;
        notice->setText("正在取消，保留原工程…");
        cancel->setEnabled(false);
    } else
        QDialog::reject();
}
void ImportWizard::dragEnterEvent(QDragEnterEvent *e) {
    if (!token && !pages->currentIndex() && !localSources(e->mimeData()).isEmpty())
        e->acceptProposedAction();
}
void ImportWizard::dropEvent(QDropEvent *e) {
    if (token || pages->currentIndex())
        return;
    addPaths(localSources(e->mimeData()));
    e->acceptProposedAction();
}
void ImportWizard::addPaths(const QStringList &paths) {
    for (auto &p : paths)
        if (!p.isEmpty() && sources->findItems(p, Qt::MatchExactly).isEmpty())
            sources->addItem(p);
    change(0);
}
void ImportWizard::change(int page) {
    pages->setCurrentIndex(page);
    QStringList labels = {"01    选择来源", "02    通道映射", "03    分组与靶标", "04    建立索引"};
    for (int i = 0; i < 4; i++)
        labels[i] =
            QString("<span style='color:%1'>%2</span>").arg(page == i ? "#52e2ca" : "#8498ae", labels[i]);
    title->setText(labels.join("&nbsp;&nbsp;&nbsp; / &nbsp;&nbsp;&nbsp;"));
    next->setText(QStringList{"检查文件", "下一步", "核对导入", "确认导入"}[page]);
    next->setEnabled(page == 0 ? sources->count() > 0 : page != 1 || !groups.empty());
    back->setEnabled(page > 0);
    notice->clear();
    if (page == 1)
        notice->setText(QString("共 %1 个文件，跳过 %2 个。悬停可查看完整路径与原因。")
                            .arg(details->rowCount())
                            .arg(std::count_if(catalog.at("files").begin(), catalog.at("files").end(),
                                               [](auto &r) { return r.at("problem") != ""; })));
}
void ImportWizard::start(bool publish) {
    indexing = publish;
    pages->setEnabled(false);
    next->setEnabled(false);
    back->setEnabled(false);
    notice->setText(publish ? "正在建立索引…" : "正在校验文件…");
    Paths files;
    for (int i = 0; i < sources->count(); i++)
        files.push_back(fs::u8path(sources->item(i)->text().toStdString()));
    QString root;
    if (!publish) {
        auto base = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/video";
        if (QDir().mkpath(base)) {
            staging = std::make_unique<QTemporaryDir>(base + "/frames-XXXXXX");
            if (staging->isValid())
                root = staging->path();
        }
    }
    token = std::make_shared<Job>();
    token->progress = [this](string s) {
        QMetaObject::invokeMethod(
            this,
            [this, s] {
                if (token)
                    notice->setText(QString::fromStdString(s));
            },
            Qt::QueuedConnection);
    };
    BoardSpec board{cols->value(), rows->value(), mm->value() / 1000};
    watcher.setFuture(
        QtConcurrent::run([job = token, files, root, publish, data = publish ? catalog : J(), board] {
            ImportBatch result;
            try {
                if (publish) {
                    if (inputSummary(data).at("images") != 0)
                        result.input = indexImages(data, board, *job);
                } else {
                    result.data = scanInputs(files, *job);
                    extractVideo(result.data, root, *job);
                }
            } catch (const Cancelled &) {
            } catch (const std::exception &e) {
                result.error = QString::fromUtf8(e.what());
            }
            return result;
        }));
}
void ImportWizard::finish() {
    auto result = watcher.result();
    bool aborted = token->cancel;
    token.reset();
    if (aborted) {
        QDialog::reject();
        return;
    }
    pages->setEnabled(true);
    if (!result.error.isEmpty()) {
        change(pages->currentIndex());
        notice->setText(result.error);
        return;
    }
    if (indexing) {
        input = std::move(result.input);
        for (auto &row : catalog.at("files"))
            if (row.contains("video") && staging)
                staging->setAutoRemove(false);
        accept();
    } else {
        catalog = std::move(result.data);
        render();
        change(1);
    }
}
void ImportWizard::render() {
    groups.clear();
    mapping->setRowCount(0);
    auto &files = catalog.at("files");
    details->setRowCount(int(files.size()));
    std::map<QString, int> indices;
    for (int i = 0; i < int(files.size()); i++) {
        auto &row = files.at(i);
        QString path = q(row.at("path")), channel = q(row.at("channel")), size = describeSize(row);
        QString issue = q(row.at("problem"));
        fill(details, i,
             {path, channel, size, q(row.at("encoding")), QString::number(row.at("bytes").get<qulonglong>()),
              row.contains("pts_seconds") && row.at("pts_seconds").is_string() ? q(row.at("pts_seconds"))
                                                                               : "—",
              issue.isEmpty() ? "可读取" : issue});
        details->item(i, 0)->setText(QFileInfo(path).fileName());
        if (!issue.isEmpty()) {
            details->item(i, 6)->setForeground(QColor("#ffc06c"));
            continue;
        }
        if (row.at("kind") == "video")
            continue;
        QString location = row.contains("video") ? q(row.at("video")) : QFileInfo(path).absolutePath();
        auto description = kind(row) + "   " + size;
        auto key = location + "|" + description + "|" + channel;
        auto [it, fresh] = indices.emplace(key, int(groups.size()));
        int n = it->second;
        if (fresh) {
            groups.emplace_back();
            mapping->insertRow(n);
            fill(mapping, n, {QFileInfo(location).fileName(), "", "", "", "", ""}, 3);
            mapping->item(n, 0)->setToolTip(location + " / " + channel);
            mapping->item(n, 1)->setText(description);
            mapping->item(n, 3)->setText(channel);
        }
        groups[n].push_back(i);
        mapping->item(n, 2)->setText(QString::number(groups[n].size()));
    }
    sample->clear();
    if (!groups.empty())
        mapping->setCurrentCell(0, 0);
}
void ImportWizard::samples(int i) {
    if (i < 0 || i >= int(groups.size()))
        return;
    auto &ids = groups[i];
    auto &files = catalog.at("files");
    details->setCurrentCell(ids.front(), 0);
    if (files.at(ids.front()).at("kind") == "profile") {
        sample->setTextFormat(Qt::PlainText);
        sample->setWordWrap(true);
        sample->setText(QString::fromStdString(files.at(ids.front()).at("profile").dump()));
        return;
    }
    QPixmap strip(630, 104);
    strip.fill(QColor("#0b1421"));
    QPainter p(&strip);
    p.setPen(QColor("#9ddbcc"));
    int x = 0;
    for (int id : {ids.front(), ids[ids.size() / 2], ids.back()}) {
        auto path = q(files.at(id).at("path"));
        QImageReader reader(path);
        reader.setScaledSize(reader.size().scaled(202, 80, Qt::KeepAspectRatio));
        auto im = reader.read();
        p.drawImage(x + 105 - im.width() / 2, 0, im);
        p.drawText(QRect(x, 80, 210, 24), Qt::AlignCenter,
                   QFontMetrics(p.font()).elidedText(QFileInfo(path).fileName(), Qt::ElideMiddle, 192));
        x += 210;
    }
    p.end();
    sample->setPixmap(strip);
}

void ImportWizard::map() {
    active->clear();
    QMap<QString, QString> identity;
    for (int i = 0; i < int(groups.size()); i++) {
        auto field = [this, i](int c) { return mapping->item(i, c)->text().trimmed(); };
        QString channel = field(3), serial = field(4), mount = field(5);
        if (channel.isEmpty() || channel.size() > 64 || channel.contains('/') || channel.contains('\\')) {
            notice->setText("请输入 1 至 64 字的通道名，不含目录分隔符");
            return;
        }
        if (identity.contains(channel) && identity[channel] != serial + "|" + mount) {
            notice->setText("同名通道的序列号或安装位不一致，请检查映射");
            return;
        }
        identity[channel] = serial + "|" + mount;
        for (int index : groups[i]) {
            auto &row = catalog.at("files").at(index);
            row["channel"] = channel.toStdString();
            if (row.contains("video")) {
                for (auto &source : catalog.at("files")) {
                    if (source.at("path") == row.at("video")) {
                        source["channel"] = row.at("channel");
                        break;
                    }
                }
            }
            row["serial"] = serial.toStdString();
            row["mount"] = mount.toStdString();
            if (row.at("kind") == "image") {
                QString label = channel + "   /   " + describeSize(row);
                if (active->findText(label) < 0)
                    active->addItem(label, index);
            }
        }
    }
    bool photos = active->count() > 0;
    if (!photos)
        active->addItem("仅添加已有内参，保留工程和求解结果", -1);
    for (QWidget *w :
         {static_cast<QWidget *>(active), static_cast<QWidget *>(motion), static_cast<QWidget *>(session),
          static_cast<QWidget *>(cols), static_cast<QWidget *>(rows), static_cast<QWidget *>(mm)})
        w->setEnabled(photos);
    change(2);
}
void ImportWizard::confirm() {
    int i = active->currentData().toInt();
    if (i >= 0) {
        auto &r = catalog.at("files").at(i);
        catalog["active_channel"] = r.at("channel");
        catalog["size"] = r.at("size");
        catalog["session"] = session->text().toStdString();
        catalog["motion"] = motion->currentIndex() ? "dynamic" : "static";
    } else {
        catalog["active_channel"] = "";
        catalog["size"] = {0, 0};
    }
    auto summary = inputSummary(catalog);
    auto text = QString("%1\n\n选中图像    %2 张       已有内参    %3 份       跳过    %4 个文件\n\n")
                    .arg(active->currentText())
                    .arg(summary.at("images").get<int>())
                    .arg(summary.at("profiles").get<int>())
                    .arg(summary.at("skipped").get<int>());
    if (i >= 0)
        text +=
            QString("棋盘内角点    %1 × %2       方格    %3 mm       "
                    "%4\n\n将替换当前工作区，请先保存需要保留的修改。确认后检测角点，不会自动启动求解。\n\n")
                .arg(cols->value())
                .arg(rows->value())
                .arg(mm->value())
                .arg(motion->currentText());
    receipt->setText(text + "已有内参作为独立档案保存。使用前请核对镜头、裁剪、对焦、变焦和机内校正。");
    change(3);
}
} // namespace studio
