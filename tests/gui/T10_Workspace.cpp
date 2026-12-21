#include "gui/MonoWorkspace.hpp"
#include <QtTest>
#include "storage/ProjectStore.hpp"
class Check : public QObject {
    Q_OBJECT
  private slots:
    void lateCompletion() {
        Workspace w;
        std::promise<void> entered, release;
        auto go = release.get_future().share();
        w.work(
            [&](Request &r, RunSet &s, Job &j) {
                entered.set_value();
                go.wait_for(std::chrono::seconds(3));
                s.id = "old";
                j.progress("old progress");
            },
            Workspace::Action::Other);
        auto first = w.ticket;
        QVERIFY(entered.get_future().wait_for(std::chrono::seconds(2)) == std::future_status::ready);
        w.cancelBtn->click();
        w.request.options["seed"] = 88;
        w.work([](Request &r, RunSet &s, Job &) { s.id = r.options.at("seed").dump(); },
               Workspace::Action::Other);
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 2000);
        release.set_value();
        QVERIFY(first.done.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
        QTest::qWait(60);
        QCOMPARE(w.set.id, string("88"));
        QVERIFY(!w.log->toPlainText().contains("old progress"));
        QVERIFY(!w.busy);
    }
    void workspace() {
        Workspace w;
        w.resize(1366, 768);
        w.show();
        QTest::qWait(150);
        QVERIFY(!w.exportBtn->isEnabled());
        QVERIFY(w.request.frames.empty());
        auto snap = [&](QString n) {
            QApplication::processEvents();
            w.grab().save(n + ".png");
        };
        snap("empty");
        auto path = fs::absolute("../../data/wide");
        if (!fs::exists(path))
            QSKIP("BLOCKED_REAL_DATA");
        w.cols->setValue(8);
        w.import(path, {});
        w.cancelBtn->click();
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QVERIFY(w.set.runs.empty());
        w.import(path, {});
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QCOMPARE(int(w.request.frames.size()), 34);
        w.start(true);
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 120000);
        QVERIFY(w.exportBtn->isEnabled());
        snap("mono");
        auto previous = w.set.id;
        auto previousSize = w.history.size();
        w.work(
            [](Request &r, RunSet &result, Job &) {
                r.options["seed"] = 101;
                result = {};
                result.runs["eucm"].doc = {{"status", "failed"}, {"reason", "rejected initialization"}};
            },
            Workspace::Action::Solve);
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 3000);
        QVERIFY(w.log->toPlainText().contains("rejected initialization"));
        QCOMPARE(w.set.id, previous);
        QCOMPARE(w.history.size(), previousSize);
        QVERIFY(w.exportBtn->isEnabled());
        w.model->setCurrentIndex(2);
        snap("DS");
        w.model->setCurrentIndex(3);
        snap("EUCM");
        QVERIFY(w.current()->ok());
        QTemporaryDir tmp;
        QVERIFY(tmp.isValid());
        auto out = tmp.path() + "/cli";
        QProcess cli;
        cli.start(QCoreApplication::applicationDirPath() + "/calib_cli",
                  {"mono", "--images", QString::fromStdString(path.u8string()), "--board", "8x6",
                   "--square-mm", "30", "--model", "eucm", "--output", out});
        QVERIFY(cli.waitForFinished(90000));
        QVERIFY2(cli.exitCode() == 0, cli.readAllStandardError().constData());
        auto d = J::parse(bytes(fs::u8path(out.toStdString()) / "eucm/result.json"));
        QVERIFY(d.at("parameters") == w.current()->seed.k.params());
        auto uncertainty = w.findChild<QPushButton *>("uncertainty");
        QVERIFY(uncertainty && uncertainty->isEnabled());
        QVERIFY(w.params->item(0, 2)->toolTip().contains("σ"));
        QVERIFY(d.at("quality").at("uncertainty") == w.current()->doc.at("quality").at("uncertainty"));
        QTimer::singleShot(120, []() {
            auto modal = QApplication::activeModalWidget();
            if (modal) {
                modal->grab().save("uncertainty.png");
                modal->close();
            }
        });
        uncertainty->click();
        QVERIFY(fs::exists("uncertainty.png"));
        auto roiTab = w.findChild<QWidget *>("regionTab");
        QVERIFY(roiTab);
        auto region = roiTab->findChild<QLabel *>("regionStats");
        auto clear = roiTab->findChild<QPushButton *>("clearRegion");
        QVERIFY(region && clear);
        QString originalParameters = QString::fromStdString(w.current()->seed.k.params().dump());
        w.tabs->setCurrentWidget(roiTab);
        w.canvas->fit();
        auto drag = [&] {
            auto end = w.canvas->mapFromScene(QPointF(240, 150));
            auto start = w.canvas->mapFromScene(QPointF(1040, 650));
            QTest::mousePress(w.canvas->viewport(), Qt::LeftButton, Qt::ShiftModifier, start);
            QTest::mouseMove(w.canvas->viewport(), end);
            QTest::mouseRelease(w.canvas->viewport(), Qt::LeftButton, Qt::ShiftModifier, end);
        };
        drag();
        auto regionData = [&]() { return projectData(w.request, w.set, path).value("measurement_roi", J()); };
        auto rect = regionData();
        QVERIFY(rect.is_array());
        QVERIFY(abs(rect[0].get<int>() - 240) < 8);
        QVERIFY(abs(rect[3].get<int>() - 500) < 12);
        QVERIFY(region->text().contains("未打开"));
        QVERIFY(w.exportBtn->isEnabled());
        QCOMPARE(QString::fromStdString(w.current()->seed.k.params().dump()), originalParameters);
        snap("measurement");
        clear->click();
        QVERIFY(regionData().is_null());
        w.view->setCurrentIndex(3);
        drag();
        QVERIFY(regionData().is_null());
        w.view->setCurrentIndex(2);
        drag();
        w.tabs->setCurrentIndex(0);
        w.advanced->setChecked(true);
        QCOMPARE(w.manualCamera().at("source").get<string>(), string("manual"));
        w.advanced->setChecked(false);
        QVERIFY(w.bars->ids.size() > 2);
        QTest::mouseClick(w.bars, Qt::LeftButton, {}, QPoint(4, 10));
        QCOMPARE(w.selected, w.bars->ids.front());
        w.tabs->setCurrentIndex(2);
        snap("comparison");
        QTimer::singleShot(150, []() {
            auto modal = QApplication::activeModalWidget();
            if (modal) {
                modal->grab().save("quality.png");
                modal->close();
            }
        });
        w.checks();
        QVERIFY(fs::exists("quality.png"));
        w.tabs->setCurrentIndex(0);
        w.aux->setCurrentIndex(1);
        w.worst();
        snap("worst");
        QTimer::singleShot(120, []() {
            auto d = QApplication::activeModalWidget();
            if (d) {
                d->grab().save("export.png");
                d->close();
            }
        });
        w.exportDialog();
        auto file = fs::path("ui-project-" + std::to_string(cv::getTickCount()) + ".json");
        w.save(file);
        {
            auto v2dir = fs::u8path(tmp.path().toStdString()) / "v2";
            studio::migrate(file, v2dir);
            Workspace rerun;
            rerun.open(v2dir / "project.json");
            rerun.model->setCurrentIndex(3);
            rerun.rerunProject();
            QTRY_VERIFY_WITH_TIMEOUT(!rerun.busy, 90000);
            QVERIFY2(rerun.valid(), qPrintable(rerun.note->text()));
            QVERIFY(rerun.set.id != w.set.id);
            QVERIFY(rerun.current()->doc.at("parameters") == w.current()->doc.at("parameters"));
            QVERIFY(fs::is_regular_file(v2dir / "runs" / rerun.set.id / "checksums.json"));
            rerun.open(v2dir / "project.json");
            QVERIFY(rerun.note->text().contains("可用 1"));
        }
        w.open(file);
        fs::remove(file);
        QVERIFY(regionData() == rect);
        QVERIFY(w.exportBtn->isEnabled());
        w.reference = w.request;
        w.A = w.set;
        w.start(false, true);
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QVERIFY(!w.finalBtn->isEnabled());
        QVERIFY(!region->text().contains("未打开"));
        auto versions = w.findChild<QPushButton *>("versions");
        QVERIFY(versions && versions->isEnabled());
        auto archive = fs::u8path(tmp.path().toStdString()) / "history.json";
        w.save(archive);
        auto project = J::parse(bytes(archive));
        QCOMPARE(int(project.at("history").size()), 2);
        w.open(archive);
        auto migrated = archive.parent_path() / fs::u8path("迁移目录");
        cli.start(QCoreApplication::applicationDirPath() + "/calib_cli",
                  {"migrate", "--project", QString::fromStdString(archive.u8string()), "--output",
                   QString::fromStdString(migrated.u8string())});
        QVERIFY(cli.waitForFinished(30000));
        QVERIFY2(cli.exitCode() == 0, cli.readAllStandardError().constData());
        QVERIFY(bytes(archive) == bytes(migrated / "backup/project.v1.json"));
        auto v2 = J::parse(bytes(migrated / "project.json"));
        QVERIFY(v2.at("mono").at("runs") == project.at("runs"));
        QVERIFY(v2.at("mono").at("A").at("runs") == project.at("A").at("runs"));
        for (int i = 0; i < 2; ++i)
            QVERIFY(v2.at("mono").at("history")[i].at("runs") == project.at("history")[i].at("runs"));
        w.open(migrated / "project.json");
        auto portable = archive.parent_path() / fs::u8path("含实拍归档");
        cli.start(QCoreApplication::applicationDirPath() + "/calib_cli",
                  {"archive", "--project", QString::fromStdString((migrated / "project.json").u8string()),
                   "--output", QString::fromStdString(portable.u8string())});
        QVERIFY(cli.waitForFinished(30000));
        QVERIFY2(cli.exitCode() == 0, cli.readAllStandardError().constData());
        w.open(portable / "project.json");
        QVERIFY(fs::equivalent(w.request.root.parent_path(), portable / "raw"));
        QVERIFY(projectData(w.request, w.set, portable).at("runs") == project.at("runs"));
        QVERIFY(w.valid() && !w.finalBtn->isEnabled());
        QVERIFY(regionData() == rect);
        auto modified = project;
        modified["frames"][0][7] = !modified["frames"][0][7].get<bool>();
        auto dirtyFile = archive.parent_path() / "dirty.json";
        writeFile(dirtyFile, modified.dump());
        auto dirty = archive.parent_path() / "dirty";
        cli.start(QCoreApplication::applicationDirPath() + "/calib_cli",
                  {"migrate", "--project", QString::fromStdString(dirtyFile.u8string()), "--output",
                   QString::fromStdString(dirty.u8string())});
        QVERIFY(cli.waitForFinished(30000));
        QVERIFY2(cli.exitCode() == 0, cli.readAllStandardError().constData());
        cli.readAllStandardOutput();
        cli.start(QCoreApplication::applicationDirPath() + "/calib_cli",
                  {"inspect", "--project", QString::fromStdString((dirty / "project.json").u8string())});
        QVERIFY(cli.waitForFinished(30000));
        QVERIFY2(cli.exitCode() == 0, cli.readAllStandardError().constData());
        auto inspection = J::parse(cli.readAllStandardOutput().toStdString());
        QVERIFY(inspection.at("sources_ok") == true);
        QVERIFY(inspection.at("snapshot_stale") == true);
        QVERIFY(inspection.at("stale_artifacts").size() > 1);
        auto bad = fs::u8path(tmp.path().toStdString()) / "broken.json";
        project["history"][0]["runs"]["eucm"]["doc"]["parameters"]["fx"] = 42;
        writeFile(bad, project.dump());
        QVERIFY_EXCEPTION_THROWN(w.open(bad), std::exception);
        QVERIFY(!w.finalBtn->isEnabled());
        bool chosen = false;
        QTimer::singleShot(120, [&] {
            auto modal = QApplication::activeModalWidget();
            if (!modal)
                return;
            modal->grab().save("versions.png");
            auto table = modal->findChild<QTableWidget *>("versionTable");
            auto restore = modal->findChild<QPushButton *>("restoreVersion");
            if (table && restore) {
                for (int i = 0; i < table->rowCount(); i++) {
                    if (table->item(i, 0)->text() == "1" && table->item(i, 1)->text() == "double_sphere") {
                        table->selectRow(i);
                        chosen = restore->isEnabled();
                        if (chosen) {
                            restore->click();
                            return;
                        }
                    }
                }
            }
            modal->close();
        });
        versions->click();
        QVERIFY(chosen);
        QCOMPARE(w.id(), string("double_sphere"));
        QVERIFY(w.valid() && w.set.finalModel.empty());
        QVERIFY(!w.finalBtn->isEnabled());
        w.import(path, {});
        w.cancelBtn->click();
        QTRY_VERIFY_WITH_TIMEOUT(!w.busy, 60000);
        QVERIFY(versions->isEnabled());
        QVERIFY(!w.A.runs.empty());
        for (auto b : w.findChildren<QPushButton *>())
            if (b->text() == "回滚 A")
                b->click();
        QVERIFY(!w.finalBtn->isEnabled());
        w.cols->setValue(9);
        QVERIFY(!w.exportBtn->isEnabled());
        QVERIFY(!uncertainty->isEnabled());
        w.resize(1920, 1080);
        snap("large");
    }
};
QTEST_MAIN(Check)
#include "T10_Workspace.moc"
