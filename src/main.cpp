// MyCAM - 2.5D contour milling CAM for CNC machining centres.
//
// Milestone 1: a working main window that can load a contour file, compute the
// toolpath and show / save the generated G-code. The OpenCASCADE 3D view and
// STEP import are added in the next milestone.

#include <QApplication>

#include "app/MainWindow.h"

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);

    QApplication::setApplicationName("MyCAM");
    QApplication::setApplicationVersion("0.2.0");
    QApplication::setOrganizationName("MyCAM");

    cam::MainWindow window;
    window.show();

    return app.exec();
}