// main.cpp - gtsedit entry point
#include "main_window.h"

#include <QApplication>

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    QApplication::setApplicationName("gtsedit");
    QApplication::setOrganizationName("gtsedit");

    MainWindow w;
    w.show();
    const QStringList args = QApplication::arguments();
    if (args.size() > 1) w.openFile(args.at(1));
    return app.exec();
}
