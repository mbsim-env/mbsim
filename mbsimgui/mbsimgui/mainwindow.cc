/*
    MBSimGUI - A fronted for MBSim.
    Copyright (C) 2012 Martin Förg

  This library is free software; you can redistribute it and/or 
  modify it under the terms of the GNU Lesser General Public 
  License as published by the Free Software Foundation; either 
  version 2.1 of the License, or (at your option) any later version. 
   
  This library is distributed in the hope that it will be useful, 
  but WITHOUT ANY WARRANTY; without even the implied warranty of 
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU 
  Lesser General Public License for more details. 
   
  You should have received a copy of the GNU Lesser General Public 
  License along with this library; if not, write to the Free Software 
  Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301 USA
*/

#include <config.h>
#include "mainwindow.h"
#include "options.h"
#include "dynamic_system_solver.h"
#include "frame.h"
#include "contour.h"
#include "object.h"
#include "link_.h"
#include "constraint.h"
#include "observer.h"
#include "integrator.h"
#include "analyzer.h"
#include "objectfactory.h"
#include "parameter.h"
#include "basic_widgets.h"
#include "treemodel.h"
#include "treeitem.h"
#include "element_view.h"
#include "parameter_view.h"
#include "file_view.h"
#include "echo_view.h"
#include "embed.h"
#include "project.h"
#include "parameter_property_dialog.h"
#include "project_property_dialog.h"
#include "parameter_property_dialog.h"
#include "xml_property_dialog.h"
#include "clone_property_dialog.h"
#include "file_editor.h"
#include "utils.h"
#include "basicitemdata.h"
#include <openmbv/mainwindow.h>
#include <utime.h>
#include <QMenu>
#include <QMenuBar>
#include <QToolBar>
#include <QStatusBar>
#include <QDockWidget>
#include <QVBoxLayout>
#include <QMessageBox>
#include <QFileDialog>
#include <QDragEnterEvent>
#include <QMimeData>
#include <QSettings>
#include <QHeaderView>
#include <QtWidgets/QDesktopWidget>
#include <QDesktopServices>
#include <QDialogButtonBox>
#include <QTextStream>
#include <QShortcut>
#include <mbxmlutils/eval.h>
#include <boost/dll.hpp>
#include <boost/filesystem/fstream.hpp>
#include <boost/algorithm/string/join.hpp>
#include <boost/algorithm/string/replace.hpp>
#include <mbxmlutilshelper/dom.h>
#include <xercesc/dom/DOMProcessingInstruction.hpp>
#include <xercesc/dom/DOMException.hpp>
#include <xercesc/dom/DOMImplementation.hpp>
#include <xercesc/dom/DOMLSSerializer.hpp>
#include <xercesc/dom/DOMNodeList.hpp>
#include <xercesc/dom/DOMComment.hpp>
#include <Inventor/nodes/SoLabel.h>
#include "dialogs.h"
#include "wizards.h"
#include <evaluator/evaluator.h>
#ifndef _WIN32
  #include <sys/vfs.h>
  #include <linux/magic.h>
#endif

using namespace std;
using namespace MBXMLUtils;
using namespace xercesc;
namespace bfs=boost::filesystem;

namespace MBSimGUI {

  MainWindow *mw;

  const string NO_FILENAME("{no filename}");
  const string NO_FILENANE_PATH(boost::filesystem::current_path().string()+"/");

  static int currentModelID = 0;
  static int sizeOfUndosSinceLastSave = 0;

  MainWindow::MainWindow(QStringList &arg) : project(nullptr), inlineOpenMBVMW(nullptr), allowUndo(true), maxUndo(100), doc(), elementBuffer(nullptr,false), parameterBuffer(nullptr,false) {
    QSettings settings;

    echoView = new EchoView();

    connect(this, &MainWindow::updateEchoView, this, &MainWindow::updateEchoViewSlot); // we always call the updateEchoView signal instead of the updateEchoViewSlot to handle threads
    connect(this, &MainWindow::updateStatusMessage, this, &MainWindow::updateStatusMessageSlot); // we always call the updateStatusMessage signal instead of the updateStatusMessageSlot to handle threads

    // initialize streams
    auto outputFunc=[this](const string &s){
      updateEchoView(s.c_str());
    };
    debugStreamFlag=std::make_shared<bool>(false);
    fmatvec::Atom::setCurrentMessageStream(fmatvec::Atom::Info      , std::make_shared<bool>(true),
      make_shared<fmatvec::PrePostfixedStream>("<span class=\"MBSIMGUI_INFO\">", "</span>", outputFunc, DOMEvalException::htmlEscaping));
    fmatvec::Atom::setCurrentMessageStream(fmatvec::Atom::Warn      , std::make_shared<bool>(true),
      make_shared<fmatvec::PrePostfixedStream>("<span class=\"MBSIMGUI_WARN\">", "</span>", outputFunc, DOMEvalException::htmlEscaping));
    fmatvec::Atom::setCurrentMessageStream(fmatvec::Atom::Debug     , debugStreamFlag             ,
      make_shared<fmatvec::PrePostfixedStream>("<span class=\"MBSIMGUI_DEBUG\">", "</span>", outputFunc, DOMEvalException::htmlEscaping));
    fmatvec::Atom::setCurrentMessageStream(fmatvec::Atom::Error     , std::make_shared<bool>(true),
      make_shared<fmatvec::PrePostfixedStream>("<span class=\"MBSIMGUI_ERROR\">", "</span>", outputFunc, DOMEvalException::htmlEscaping));
    fmatvec::Atom::setCurrentMessageStream(fmatvec::Atom::Deprecated, std::make_shared<bool>(true),
      make_shared<fmatvec::PrePostfixedStream>("<span class=\"MBSIMGUI_DEPRECATED\">", "</span>", outputFunc, DOMEvalException::htmlEscaping));
    fmatvec::Atom::setCurrentMessageStream(fmatvec::Atom::Status    , std::make_shared<bool>(true),
      make_shared<fmatvec::PrePostfixedStream>("", "\n", [this](const string &s){
        // this usually gets never called -> no need to ensure that it is only called every 250ms
        updateStatusMessage(s.c_str());
      }));

    // output type of MBXMLUtils
    if(getenv("MBXMLUTILS_ERROROUTPUT")==nullptr) {
      static char ERROROUTPUT[10000];
      strcpy(ERROROUTPUT, R"|(MBXMLUTILS_ERROROUTPUT=HTMLOUTPUT:<span class="MBXMLUTILS_ERROROUTPUT(?{sse} MBXMLUTILS_SSE:)"><a href="$+{file}?xpath=$+{xpath}(?{ecount}&amp;ecount=$+{ecount}:)(?{line}\&amp;line=$+{line}:)">$+{basefile}:$+{shorthrxpath}</a>:<br/><span class="MBXMLUTILS_MSG">$+{msg}</span></span>)|");
      putenv(ERROROUTPUT);
    }

    mw = this;

#if _WIN32
    uniqueTempDir=bfs::unique_path(bfs::temp_directory_path()/"mbsimgui_%%%%-%%%%-%%%%-%%%%");

    configPath = qgetenv("APPDATA")+"/mbsim-env/";
#else
    auto checkTMPFS=[](const bfs::path &dir) {
      struct statfs buf;
      if(statfs(dir.string().c_str(), &buf)!=0)
        return false;
      return buf.f_type==TMPFS_MAGIC;
    };
    const char *XDG_RUNTIME_DIR=getenv("XDG_RUNTIME_DIR");
    bfs::path tmpDir;
    if(XDG_RUNTIME_DIR && checkTMPFS(XDG_RUNTIME_DIR))
      tmpDir=XDG_RUNTIME_DIR;
    if(tmpDir.empty() && checkTMPFS("/dev/shm"))
      tmpDir="/dev/shm";
    if(tmpDir.empty() && XDG_RUNTIME_DIR)
      tmpDir=XDG_RUNTIME_DIR;
    if(tmpDir.empty())
      tmpDir=bfs::temp_directory_path();
    uniqueTempDir=bfs::unique_path(tmpDir/"mbsimgui_%%%%-%%%%-%%%%-%%%%");

    configPath = qgetenv("XDG_CONFIG_HOME");
    if(!configPath.isEmpty())
      configPath += "/mbsim-env/";
    else
      configPath = qgetenv("HOME")+"/.config/mbsim-env/";
#endif
    bfs::create_directories(uniqueTempDir);
    bfs::permissions(uniqueTempDir, bfs::owner_read|bfs::owner_write|bfs::owner_exe);

    QString program = QString::fromStdString((boost::dll::program_location().parent_path().parent_path()/"bin"/"mbsimxml").string());
    QStringList arguments;
    arguments << "--dumpXMLCatalog";
    arguments << (uniqueTempDir/".mbsimxml.catalog.xml").string().c_str();
    if(QProcess::execute(program,arguments)!=0)
      throw runtime_error("Failed to call mbsimxml --dumpXMLCatalog <file>.");

    mbxmlparser=DOMParser::create(uniqueTempDir/".mbsimxml.catalog.xml");
    mbxmlparserNoVal=DOMParser::create();

    fileView = new FileView;

    initInlineOpenMBV();

    auto referencedFilesDialog = new QDialog(this);
    auto *layout = new QVBoxLayout;
    referencedFilesDialog->setLayout(layout);
    layout->addWidget(fileView);
    QDialogButtonBox *buttonBox = new QDialogButtonBox(Qt::Horizontal);
    buttonBox->addButton(QDialogButtonBox::Close);
    layout->addWidget(buttonBox);
    connect(buttonBox, &QDialogButtonBox::rejected, referencedFilesDialog, &QDialog::hide);

    QMenu *fileMenu = new QMenu("File", menuBar());
    menuBar()->addMenu(fileMenu);

    QAction *action;
    action = fileMenu->addAction(QIcon::fromTheme("document-new"), "New", this, &MainWindow::newProject);
    action->setShortcut(QKeySequence::New);
    action = fileMenu->addAction(QIcon::fromTheme("document-new"), "New from template...", this, &MainWindow::newProjectFromTemplate);
    action->setShortcut(QKeySequence("Ctrl+Meta+N"));
    action->setStatusTip("New project");
    action = fileMenu->addAction(QIcon::fromTheme("document-open"), "Open...", this, QOverload<>::of(&MainWindow::loadProject));
    action->setShortcut(QKeySequence::Open);
    action->setStatusTip("Open project");
    actionSave = fileMenu->addAction(QIcon::fromTheme("document-save"), "Save", this, [=](){ saveProject(); });
    actionSave->setEnabled(false);
    actionSave->setShortcut(QKeySequence::Save);
    actionSave->setStatusTip("Save project and all references");
    actionSaveProject = fileMenu->addAction(QIcon::fromTheme("document-save"), "Save project only", this, [=](){ this->saveProject("",true,false); });
    actionSaveProject->setEnabled(false);
    actionSaveProject->setStatusTip("Save project (but not the references)");
    actionSaveProjectAs = fileMenu->addAction(QIcon::fromTheme("document-save-as"), "Save project as...", this, &MainWindow::saveProjectAs);
    actionSaveProjectAs->setEnabled(false);
    actionSaveProjectAs->setShortcut(QKeySequence::SaveAs);
    actionSaveProjectAs->setStatusTip("Save project as new file");
    actionSaveTemplate = fileMenu->addAction(QIcon::fromTheme("document-send"), "Save project as template...", this, &MainWindow::saveProjectAsTemplate);
    actionSaveTemplate->setEnabled(false);
    actionSaveTemplate->setStatusTip("Save project as new template");

    fileMenu->addSeparator();

    action = fileMenu->addAction(QIcon::fromTheme("document-open"), "Manage project templates...", this, &MainWindow::manageTemplates);
    action->setStatusTip(tr("Manage project templates"));
    action = fileMenu->addAction(QIcon::fromTheme("document-open"), "Show referenced files...", referencedFilesDialog, &QDialog::show);
    action->setStatusTip("Show a list of all referenced files");
    action = fileMenu->addAction(QIcon::fromTheme("document-properties"), "Settings...", this, &MainWindow::openOptionsMenu);
    action->setStatusTip(tr("Show settings menu"));
    action = fileMenu->addAction(QIcon::fromTheme("document-properties"), "Scene view settings...", inlineOpenMBVMW, &OpenMBVGUI::MainWindow::showSettingsDialog);
    action->setStatusTip(tr("Show settings menu of the scene view (OpenMBV)"));

    fileMenu->addSeparator();
    for (auto & recentProjectFileAct : recentProjectFileActs) {
      recentProjectFileAct = new QAction(this);
      recentProjectFileAct->setVisible(false);
      connect(recentProjectFileAct, &QAction::triggered, this, &MainWindow::openRecentProjectFile);
    }
    for (auto & recentProjectFileAct : recentProjectFileActs)
      fileMenu->addAction(recentProjectFileAct);
    updateRecentProjectFileActions();

    fileMenu->addSeparator();

    action = fileMenu->addAction(QIcon::fromTheme("application-exit"), "E&xit", this, &MainWindow::close);
    action->setShortcut(QKeySequence::Quit);
    action->setStatusTip(tr("Exit the application"));

    // filter settings
    OpenMBVGUI::AbstractViewFilter::setFilterType(static_cast<OpenMBVGUI::AbstractViewFilter::FilterType>(settings.value("mainwindow/filter/type", 0).toInt()));
    OpenMBVGUI::AbstractViewFilter::setCaseSensitive(settings.value("mainwindow/filter/casesensitivity", false).toBool());
    // We cannot use the new Qt function pointer-based connection mechanism here since this seems not to work
    // on Windows if the signal and slot lives in different DLLs as it is for the following two connections.
    // Hence, we keep here the old macro base mechanism and use Q_OBJECT and moc for this class.
    connect(OpenMBVGUI::AbstractViewFilter::staticObject(), SIGNAL(optionsChanged()), this, SLOT(abstractViewFilterOptionsChanged()));

    elementView = new ElementView;
    elementView->setModel(new ElementTreeModel(this));
    elementView->setColumnWidth(0,250);
    elementView->setColumnWidth(1,200);
    elementView->hideColumn(1);
    elementViewFilter = new OpenMBVGUI::AbstractViewFilter(elementView);
    elementViewFilter->setColumnMap(unordered_map<QString,pair<int,QString>>({
          {"" , {0,"name"}},
          {"#", {2,"comment"}},
          {":", {3,"type"}}
          }));
    elementViewFilter->hide();
    // if new rows get insert update the item in the AbstractViewFilter
    connect(elementView->model(), &QAbstractItemModel::rowsInserted, this, [this](const QModelIndex &parent, int first, int last) {
      for(int r=first; r<=last; ++r)
        elementViewFilter->updateItem(elementView->model()->index(r,0,parent));
    });

    parameterView = new ParameterView;
    parameterView->setModel(new ParameterTreeModel(this));
    parameterView->setColumnWidth(0,150);
    parameterView->setColumnWidth(1,200);
    parameterViewFilter = new OpenMBVGUI::AbstractViewFilter(parameterView);
    parameterViewFilter->setColumnMap(unordered_map<QString,pair<int,QString>>({
          {"" , {0,"name"}},
          {"$", {1,"value"}},
          {"#", {2,"comment"}},
          {":", {3,"type"}}
          }));
    parameterViewFilter->hide();

    auto editMenu = new QMenu("Edit", menuBar());
    action = editMenu->addAction(QIcon::fromTheme("document-properties"), "Edit", this, &MainWindow::edit);
    action->setShortcut(QKeySequence("Ctrl+E"));
    editMenu->addSeparator();
    actionUndo = editMenu->addAction(QIcon::fromTheme("edit-undo"), "Undo", this, &MainWindow::undo);
    actionUndo->setShortcut(QKeySequence::Undo);
    actionUndo->setDisabled(true);
    actionRedo = editMenu->addAction(QIcon::fromTheme("edit-redo"), "Redo", this, &MainWindow::redo);
    actionRedo->setShortcut(QKeySequence::Redo);
    actionRedo->setDisabled(true);
    editMenu->addSeparator();
    action = editMenu->addAction(QIcon::fromTheme("edit-copy"), "Copy", this, &MainWindow::copy);
    action->setShortcut(QKeySequence::Copy);
    action = editMenu->addAction(QIcon::fromTheme("edit-cut"), "Cut", this, &MainWindow::cut);
    action->setShortcut(QKeySequence::Cut);
    action = editMenu->addAction(QIcon::fromTheme("edit-paste"), "Paste", this, &MainWindow::paste);
    action->setShortcut(QKeySequence::Paste);
    editMenu->addSeparator();
    action = editMenu->addAction(QIcon::fromTheme("edit-delete"), "Remove", this, &MainWindow::remove);
    action->setShortcut(QKeySequence::Delete);
    editMenu->addSeparator();
    action = editMenu->addAction(QIcon::fromTheme("go-up"), "Move up", this, &MainWindow::moveUp);
    action->setShortcut(QKeySequence("Ctrl+Up"));
    action = editMenu->addAction(QIcon::fromTheme("go-down"), "Move down", this, &MainWindow::moveDown);
    action->setShortcut(QKeySequence("Ctrl+Down"));
    menuBar()->addMenu(editMenu);

    auto runMenu = new QMenu("Run", menuBar());
    menuBar()->addMenu(runMenu);

    auto iconPath(getInstallPath()/"share"/"mbsimgui"/"icons");

    vector<QShortcut*> sc(8);
    connect(sc[0]=new QShortcut(QKeySequence("0"),this), &QShortcut::activated, this, [=](){ expandToDepth(-1); });
    connect(sc[1]=new QShortcut(QKeySequence("1"),this), &QShortcut::activated, this, [=](){ expandToDepth(0); });
    connect(sc[2]=new QShortcut(QKeySequence("2"),this), &QShortcut::activated, this, [=](){ expandToDepth(1); });
    connect(sc[3]=new QShortcut(QKeySequence("3"),this), &QShortcut::activated, this, [=](){ expandToDepth(2); });
    connect(sc[4]=new QShortcut(QKeySequence("4"),this), &QShortcut::activated, this, [=](){ expandToDepth(3); });
    connect(sc[5]=new QShortcut(QKeySequence("5"),this), &QShortcut::activated, this, [=](){ expandToDepth(4); });
    connect(sc[6]=new QShortcut(QKeySequence("Shift++"),this), &QShortcut::activated, this, [=](){ expandToDepth(1000); });
    connect(sc[7]=new QShortcut(QKeySequence("Shift+-"),this), &QShortcut::activated, this, [=](){ expandToDepth(-1); });

    auto sceneViewMenu = inlineOpenMBVMW->getSceneViewMenu();
    sceneViewMenu->removeAction(sceneViewMenu->findChild<QAction*>("MainWindow::sceneViewMenu::releaseCamera"));
    menuBar()->addMenu(sceneViewMenu);

    // Shortcuts Ctrl+Z und Ctrl+Shift+Z cause problmes as they are already used within file menu. So we add a modifier key to the shurtcuts.
    auto actions = inlineOpenMBVMW->actions();
    for (int i = 0; i < actions.size(); ++i) {
      if(actions.at(i)->shortcut() ==  QKeySequence("Ctrl+Z"))
	actions.at(i)->setShortcut(QKeySequence("Ctrl+Meta+Z"));
      else if(actions.at(i)->shortcut() ==  QKeySequence("Ctrl+Shift+Z"))
	actions.at(i)->setShortcut(QKeySequence("Ctrl+Meta+Shift+Z"));
    }

    auto autorefreshAction = new QAction(Utils::QIconCached(QString::fromStdString((iconPath/"auto-reload.svg").string())),
                                                 "Auto refresh scene view", this);
    connect(autorefreshAction, &QAction::triggered, [this](bool checked){
      QSettings settings;
      settings.setValue("mainwindow/options/autorefresh", checked);
      if(checked)
        refresh();
    });
    autorefreshAction->setCheckable(true);
    autorefreshAction->setChecked(settings.value("mainwindow/options/autorefresh", true).toBool());

    solverInitialProj=new QAction(Utils::QIconCached(QString::fromStdString((iconPath/"skip-initial-proj.svg").string())),
                                                 "Skip initial projection for scene view", this);
    connect(solverInitialProj, &QAction::triggered, [this](bool checked){
      QSettings settings;
      settings.setValue("mainwindow/options/solver/skipinitialproj", checked);
      refresh();
    });
    solverInitialProj->setCheckable(true);
    solverInitialProj->setChecked(settings.value("mainwindow/options/solver/skipinitialproj", false).toBool());

    auto miscMenu = new QMenu("Misc", menuBar());
    menuBar()->addMenu(miscMenu);

    auto exportMenu = new QMenu("Data Export", menuBar());

    actionSaveDataAs = exportMenu->addAction("Export all data", this, &MainWindow::saveDataAs);
    actionSaveMBSimH5DataAs = exportMenu->addAction("Export MBSim data file", this, &MainWindow::saveMBSimH5DataAs);
    actionSaveOpenMBVDataAs = exportMenu->addAction("Export OpenMBV data", this, &MainWindow::saveOpenMBVDataAs);
    actionSaveStateVectorAs = exportMenu->addAction("Export state vector", this, &MainWindow::saveStateVectorAs);
    actionSaveStateTableAs = exportMenu->addAction("Export state table", this, &MainWindow::saveStateTableAs);
    actionSaveLinearSystemAnalysisAs = exportMenu->addAction("Export linear system analysis", this, &MainWindow::saveLinearSystemAnalysisAs);

    menuBar()->addMenu(exportMenu);

    auto *dockMenu=new QMenu("Docks", menuBar());
    menuBar()->addMenu(dockMenu);

    QMenu *toolMenu = new QMenu("Tools", menuBar());
    menuBar()->addMenu(toolMenu);

    QMenu *helpMenu = new QMenu("Help", menuBar());
    helpMenu->addAction(QIcon::fromTheme("help-www"), "MBSim-Environment WWW...", [](){
      QDesktopServices::openUrl(QUrl("https://www.mbsim-env.de"));
    });
    helpMenu->addAction(QIcon::fromTheme("help-xml"), "XML Help...", [=](){
      QDesktopServices::openUrl(QUrl::fromLocalFile(QString::fromStdString((getInstallPath()/"share"/"mbxmlutils"/"doc"/"http___www_mbsim-env_de_MBSimXML"/"mbsimxml.html").string())));
    });
    helpMenu->addAction(QIcon::fromTheme("help-relnotes"), "Release notes...", this, &MainWindow::relnotes);
    helpMenu->addAction(QIcon::fromTheme("help-about"), "About...", this, &MainWindow::about);
    menuBar()->addMenu(helpMenu);

    QToolBar *runBar = addToolBar("Run Toolbar");
    toolMenu->addAction(runBar->toggleViewAction());
    runBar->setObjectName("toolbar/run");
    actionSimulate = runBar->addAction(style()->standardIcon(QStyle::StandardPixmap(QStyle::SP_MediaPlay)),"Start simulation");
    runMenu->addAction(actionSimulate);
    actionSimulate->setStatusTip(tr("Simulate the multibody system"));
    connect(actionSimulate,&QAction::triggered,this,&MainWindow::simulate);
    auto *actionStop = runBar->addAction(style()->standardIcon(QStyle::StandardPixmap(QStyle::SP_MediaStop)),"Stop simulation");
    runMenu->addAction(actionStop);
    connect(actionStop,&QAction::triggered,this,&MainWindow::stop);
    auto *actionTerminate = runBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"kill.svg").string())),"Terminate background tasks");
    runMenu->addAction(actionTerminate);
    connect(actionTerminate,&QAction::triggered,this,&MainWindow::terminate);
    auto *actionKill = runMenu->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"kill.svg").string())),"Kill background tasks");
    connect(actionKill,&QAction::triggered,this,&MainWindow::kill);
    actionOpenMBV = runBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"openmbv.svg").string())),"OpenMBV");
    runMenu->addAction(actionOpenMBV);
    connect(actionOpenMBV,&QAction::triggered,this,&MainWindow::openmbv);
    actionH5plotserie = runBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"h5plotserie.svg").string())),"H5plotserie");
    runMenu->addAction(actionH5plotserie);
    connect(actionH5plotserie,&QAction::triggered,this,&MainWindow::h5plotserie);
    actionLinearSystemAnalysis = runBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"eigenanalysis.svg").string())),"Linear system analysis");
    runMenu->addAction(actionLinearSystemAnalysis);
    connect(actionLinearSystemAnalysis,&QAction::triggered,this,&MainWindow::linearSystemAnalysis);
    actionStateTable = runBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"state_table.svg").string())),"Show state table");
    runMenu->addAction(actionStateTable);
    connect(actionStateTable,&QAction::triggered,this,&MainWindow::showStateTable);

    QToolBar *miscBar = addToolBar("Misc Toolbar");
    miscBar->setObjectName("toolbar/misc");
    toolMenu->addAction(miscBar->toggleViewAction());
    actionCreateFMU = miscBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"FMI_bare.svg").string())),"Create FMU");
    miscMenu->addAction(actionCreateFMU);
    connect(actionCreateFMU,&QAction::triggered,this,&MainWindow::createFMU);
    QAction *actionFem = miscBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"fbt.svg").string())),"Flexible body tool");
    miscMenu->addAction(actionFem);
    connect(actionFem,&QAction::triggered,this,&MainWindow::flexibleBodyTool);
    QAction *actionConvert = miscBar->addAction(Utils::QIconCached(QString::fromStdString((iconPath/"convert.svg").string())),"Convert file");
    miscMenu->addAction(actionConvert);
    connect(actionConvert,&QAction::triggered,this,&MainWindow::convertDocument);

    QToolBar *sceneViewToolBar = inlineOpenMBVMW->getSceneViewToolBar();
    addToolBar(sceneViewToolBar);
    sceneViewToolBar->show();
    sceneViewToolBar->setObjectName("toolbar/sceneview");
    toolMenu->addAction(sceneViewToolBar->toggleViewAction());
    sceneViewToolBar->insertSeparator(sceneViewToolBar->actions()[0]);
    auto *actionRefresh = new QAction(Utils::QIconCached(QString::fromStdString((iconPath/"reload.svg").string())),"Refresh scene view", this);
    sceneViewToolBar->insertAction(sceneViewToolBar->actions()[0], solverInitialProj);
    sceneViewToolBar->insertAction(sceneViewToolBar->actions()[0], autorefreshAction);
    sceneViewToolBar->insertAction(sceneViewToolBar->actions()[0], actionRefresh);

    sceneViewMenu->insertSeparator(sceneViewMenu->actions()[0]);
    sceneViewMenu->insertAction(sceneViewMenu->actions()[0], solverInitialProj);
    sceneViewMenu->insertAction(sceneViewMenu->actions()[0], autorefreshAction);
    sceneViewMenu->insertAction(sceneViewMenu->actions()[0], actionRefresh);
    connect(actionRefresh,&QAction::triggered,this,&MainWindow::refresh);

    fileView->setModel(new FileTreeModel(this));
    fileView->setColumnWidth(0,250);
    fileView->setColumnWidth(1,50);
    fileView->hideColumn(3);

    connect(elementView->selectionModel(), &QItemSelectionModel::currentRowChanged, this, &MainWindow::highlightElement);
    connect(elementView->selectionModel(), &QItemSelectionModel::currentRowChanged, this, &MainWindow::updateParameterTreeOnlyForCurrentElement);
    connect(elementView, &ElementView::pressed, this, &MainWindow::showElementContextMenu);

    connect(parameterView, &ParameterView::pressed, this, &MainWindow::parameterViewClicked);

    QDockWidget *dockModelTree = new QDockWidget("Element Tree", this);
    dockMenu->addAction(dockModelTree->toggleViewAction());
    dockModelTree->setFeatures(dockModelTree->features() | QDockWidget::DockWidgetVerticalTitleBar);
    dockModelTree->setObjectName("dockWidget/mbs");
    addDockWidget(Qt::LeftDockWidgetArea,dockModelTree);
    QWidget *widget1 = new QWidget(dockModelTree);
    dockModelTree->setWidget(widget1);
    auto *widgetLayout1 = new QVBoxLayout(widget1);
    widgetLayout1->setContentsMargins(0,0,0,0);
    widget1->setLayout(widgetLayout1);
    widgetLayout1->addWidget(elementViewFilter);
    widgetLayout1->addWidget(elementView);
    for(auto s: sc)
      s->setEnabled(false); // disabled per default -> will be enabled if docModelTree gets visible the first time
    connect(dockModelTree, &QDockWidget::visibilityChanged, [sc](bool visible) {
      for(auto s: sc)
        s->setEnabled(visible);
    });

    auto parView = static_cast<OptionsDialog::ParameterView>(settings.value("mainwindow/options/parameterview", static_cast<int>(OptionsDialog::ParameterView::onlyForCurrentElement)).toInt());
    dockParameterTree = new QDockWidget(
      parView==OptionsDialog::ParameterView::onlyForCurrentElement ?
        "Parameter Tree (for selected element)" :
        "Parameter Tree (all parameters)",
      this);
    dockMenu->addAction(dockParameterTree->toggleViewAction());
    dockParameterTree->setFeatures(dockParameterTree->features() | QDockWidget::DockWidgetVerticalTitleBar);
    dockParameterTree->setObjectName("dockWidget/parameters");
    addDockWidget(Qt::LeftDockWidgetArea,dockParameterTree);
    QWidget *widget3 = new QWidget(dockParameterTree);
    dockParameterTree->setWidget(widget3);
    auto *widgetLayout3 = new QVBoxLayout(widget3);
    widgetLayout3->setContentsMargins(0,0,0,0);
    widget3->setLayout(widgetLayout3);
    widgetLayout3->addWidget(parameterViewFilter);
    widgetLayout3->addWidget(parameterView);

    QDockWidget *dockEchoArea = new QDockWidget("MBSim Echo Area", this);
    dockMenu->addAction(dockEchoArea->toggleViewAction());
    dockEchoArea->setFeatures(dockEchoArea->features() | QDockWidget::DockWidgetVerticalTitleBar);
    dockEchoArea->setObjectName("dockWidget/echoArea");
    addDockWidget(Qt::BottomDockWidgetArea, dockEchoArea);
    echoView->setParent(dockEchoArea);
    dockEchoArea->setWidget(echoView);

    QWidget *centralWidget = new QWidget(this);
    setCentralWidget(centralWidget);
    auto *mainlayout = new QHBoxLayout;
    mainlayout->setContentsMargins(0,0,0,0);
    centralWidget->setLayout(mainlayout);
    mainlayout->addWidget(inlineOpenMBVMW);

    for(auto *process : {&processSimulate, &processRefresh}) {
      // if simulation process has new error output call statusBar()->showMessage(...) but only every 250ms
      connect(process,&QProcess::readyReadStandardError,[this,process]() {
        auto output=process->readAllStandardError();
        if(!output.isEmpty())
          updateStatusMessage(output);
      });
    }

    startProcessRefresh();

    autoExit = arg.contains("--autoExit");
    if(!autoExit) { // normal run (no --autoExit) -> pass also the output of process/processRefresh to readyReadStandardOutput
      startProcessSimulate();
      processSimulateFinishedConnection=connect(&processSimulate,QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
        [this](){ startProcessSimulate(false); });
      processRefreshFinishedConnection=connect(&processRefresh,QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
        this, &MainWindow::startProcessRefresh);
      for(auto *process : {&processSimulate, &processRefresh}) {
        connect(process,&QProcess::readyReadStandardOutput,[this,process]() {
          auto output=process->readAllStandardOutput();
          if(!output.isEmpty())
            updateEchoView(output);
        });
      }
    }
    else { // --autoExit case
      startProcessSimulate(true);
      // store all output of processSimulate/processRefresh in "allOutputSimulate/Refresh" and ...
      static QString allOutputSimulate, allOutputRefresh;
      for(auto &[process,allOutput] : initializer_list<pair<QProcess&,QString&>>{{processSimulate, allOutputSimulate},
                                                                                 {processRefresh, allOutputRefresh}}) {
        auto &process_=process;
        auto &allOutput_=allOutput;
        connect(&process,&QProcess::readyReadStandardOutput,[&process_,&allOutput_](){
          allOutput_+=process_.readAllStandardOutput();
          // ... if 'MBXMLUTILS_PREPROCESS_CTOR' is found in the allOutput then mbsimxml has already started
          // and we can now close the write stream to exit mbsimxml after the content is processed which will call
          // QProcess::finished at the end
          if(allOutput_.contains("MBXMLUTILS_PREPROCESS_CTOR"))
            process_.closeWriteChannel();
        });
      }
      // if QProcess::finished gets called dump all output to cout and close MainWindow
      connect(&processRefresh,QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
      [this](int exitCode, QProcess::ExitStatus exitStatus){
        allOutputRefresh+=processRefresh.readAllStandardOutput();
        cout<<allOutputRefresh.toStdString();
        if(exitCode!=0)
          setErrorOccured();
        connect(&processSimulate,QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
        [this](int exitCode, QProcess::ExitStatus exitStatus){
          allOutputSimulate+=processSimulate.readAllStandardOutput();
          cout<<allOutputSimulate.toStdString();
          if(exitCode!=0)
            setErrorOccured();
          auto ret=close();
          (void)ret;
          assert(ret);
        });
        simulate();
      });
      // do not show the error dialog if a hidden parameter cannot be evaluated
      HiddenParErrorDialog::show = false;
    }

    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);

    QString projectFile;
    QRegExp filterProject(".+\\.mbsx");
    QDir dir;
    dir.setFilter(QDir::Files);
    for(auto & it : arg) {
      if(it[0]=='-') continue;
      dir.setPath(it);
      if(dir.exists()) {
        QStringList file=dir.entryList();
        for(int j=0; j<file.size(); j++) {
          if(projectFile.isEmpty() and filterProject.exactMatch(file[j]))
            projectFile = dir.path()+"/"+file[j];
        }
        continue;
      }
      if(QFile::exists(it)) {
        if(projectFile.isEmpty())
          projectFile = it;
        continue;
      }
    }

    if(projectFile.size())
      loadProject(QDir::current().absoluteFilePath(projectFile));
    else if(settings.value("mainwindow/options/createnewprojectonstartup", true).toBool())
      newProject();
    else {
      setProcessActionsEnabled(false);
      setSimulateActionsEnabled(false);
    }

    setAcceptDrops(true);

    connect(&autoSaveTimer, &QTimer::timeout, this, &MainWindow::autoSaveProject);
    autoSaveTimer.start(settings.value("mainwindow/options/autosaveinterval", 5).toInt()*60000);

    setWindowIcon(Utils::QIconCached(QString::fromStdString((iconPath/"mbsimgui.svg").string())));

    openOptionsMenu(true);
  }

  void MainWindow::autoSaveProject() {
    saveProject("./.Project.mbsx",false,true);
  }

  void MainWindow::initInlineOpenMBV() {
    std::list<string> arg;
    arg.emplace_back("--winst");
    arg.push_back((getInstallPath()/"share"/"mbsimgui"/"inlineopenmbv.ombvwinst").string());
    arg.emplace_back("--hdf5RefreshDelta");
    arg.emplace_back("0");
    inlineOpenMBVMW = new OpenMBVGUI::MainWindow(arg);
    // QMainWindow (base of OpenMBVGUI::MainWindow) set the window flag Qt::Window in its ctor but we use here QMainWindow as a widget
    // -> reset the windows flag to Qt::Widget
    inlineOpenMBVMW->setWindowFlags(Qt::Widget);


    // We cannot use the new Qt function pointer-based connection mechanism here since this seems not to work
    // on Windows if the signal and slot lives in different DLLs as it is for the following two connections.
    // Hence, we keep here the old macro base mechanism and use Q_OBJECT and moc for this class.
    connect(inlineOpenMBVMW, SIGNAL(objectSelected(std::string, OpenMBVGUI::Object*)), this, SLOT(selectElement(const std::string&, OpenMBVGUI::Object*)));
    connect(inlineOpenMBVMW, SIGNAL(objectDoubleClicked(std::string, OpenMBVGUI::Object*)), this, SLOT(openMBVObjectDoubleClicked(std::string, OpenMBVGUI::Object*)));
    connect(inlineOpenMBVMW, SIGNAL(fileReloaded(OpenMBVGUI::Group*)), this, SLOT(fileReloadedSlot()));

#if BOOST_VERSION >= 107400
    using bfs__copy_options = bfs::copy_options;
    bfs::copy_options overwrite_existing = bfs::copy_options::overwrite_existing;
#else
    using bfs__copy_options = bfs::copy_option;
    bfs::copy_option overwrite_existing = bfs::copy_option::overwrite_if_exists;
#endif
    // bugfix version for bfs::copy_file which is at least buggy in boost 1.74
    auto bfs__copy_file = [](const bfs::path &src, const bfs::path &dst, bfs__copy_options options) {
      bfs::ifstream s(src, ios_base::binary);
      bfs::ofstream d(dst, ios_base::binary);
      char buffer[10240];
      while(true) {
        s.read(buffer, 10240);
        auto size=s.gcount();
        if(size==0)
          break;
        d.write(buffer, size);
      }
    };
    bfs__copy_file(getInstallPath()/"share"/"mbsimgui"/"MBS_tmp.ombvx",  uniqueTempDir/"MBS_tmp.ombvx",  overwrite_existing);
    bfs__copy_file(getInstallPath()/"share"/"mbsimgui"/"MBS_tmp.ombvh5", uniqueTempDir/"MBS_tmp.ombvh5", overwrite_existing);
    inlineOpenMBVMW->openFile((uniqueTempDir/"MBS_tmp.ombvh5").string());
    // viewAllSlot is delayed to ensure that the scence graph if fully build and update before viewAllSlot is called
    QTimer::singleShot(0, [this](){
      inlineOpenMBVMW->viewAllSlot();
    });
  }

  void MainWindow::fileReloadedSlot() {
    // call view all for the very first time
    if(callViewAllAfterFileReloaded)
      // viewAllSlot is delayed (two times, since openFileDialog is a slot itself) to ensure that the scence graph if fully build and update before viewAllSlot is called
      QTimer::singleShot(0, [this](){
        QTimer::singleShot(0, [this](){
          inlineOpenMBVMW->viewAllSlot();
        });
      });
    callViewAllAfterFileReloaded = false;

    // re-highlight object
    QModelIndex index = elementView->selectionModel()->currentIndex();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    auto *element=dynamic_cast<Element*>(model->getItem(index)->getItemData());
    if(element)
      highlightObject(element->getID());

    // set to not-outdated if the modelID of the scene view matches the currentModelID
    auto modelIDLabel = static_cast<SoLabel*>(SoNode::getByName("mbsimgui_modelID"));
    if(modelIDLabel) {
      int modelID = atoi(modelIDLabel->label.getValue().getString());
      if(currentModelID == modelID)
        setSceneViewOutdated(false);
    }
  }

  MainWindow::~MainWindow() {
    // delete the inline openmbv window very early to release the hdf5 read locks hold by it before the processRefresh process is tried to destroyed
    centralWidget()->layout()->removeWidget(inlineOpenMBVMW);
    delete inlineOpenMBVMW;

    disconnect(processRefreshFinishedConnection);
    disconnect(processSimulateFinishedConnection);
    for(auto *process : {&processSimulate, &processRefresh, &processCreateFMU}) {
      // try normal exit (wait 500ms)
      process->closeWriteChannel();
      process->waitForFinished(500);
      if(process->state()!=QProcess::NotRunning) {
        // send exit signal (wait 5000ms)
        process->terminate();
        process->waitForFinished(5000);
        if(process->state()!=QProcess::NotRunning)
          // send kill signal
          process->kill();
      }
      if(process->exitStatus()!=QProcess::NormalExit || process->exitCode()!=0)
        setErrorOccured();
    }
    if(lsa) delete lsa;
    if(st) delete st;
    // use nothrow boost::filesystem functions to avoid exceptions in this dtor
    boost::system::error_code ec;
    bfs::remove_all(uniqueTempDir, ec);
    bfs::remove("./.Project.mbsx", ec);
    auto *pmodel = static_cast<ParameterTreeModel*>(parameterView->model());
    pmodel->removeRows(pmodel->index(0,0).row(), pmodel->rowCount(QModelIndex()), QModelIndex());
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    model->removeRows(model->index(0,0).row(), model->rowCount(QModelIndex()), QModelIndex());
    auto *fmodel = static_cast<FileTreeModel*>(fileView->model());
    fmodel->removeRows(fmodel->index(0,0).row(), fmodel->rowCount(QModelIndex()), QModelIndex());
    delete project;
  }

  void MainWindow::updateUndos() {
    currentModelID++;
    setSceneViewOutdated(true);
    QMainWindow::setWindowModified(true);
    auto oldDoc = shared_ptr<DOMDocument>(static_cast<DOMDocument*>(doc->cloneNode(true)));
    oldDoc->setDocumentURI(X()%D(doc)->getDocumentFilename().string());
    auto u = vector<shared_ptr<DOMDocument>>(1+file.size());
    u[0] = oldDoc;
    for(int i=0; i<file.size();i++) {
      auto oldDoc = shared_ptr<DOMDocument>(static_cast<DOMDocument*>(file[i]->getXMLDocument()->cloneNode(true)));
      oldDoc->setDocumentURI(X()%D(file[i]->getXMLDocument())->getDocumentFilename().string());
      u[i+1] = oldDoc;
    }
    undos.push_back(u);
    if(undos.size() > maxUndo) {
      undos.pop_front();
      sizeOfUndosSinceLastSave=-1;
    }
    redos.clear();
    if(allowUndo) actionUndo->setEnabled(true);
    actionRedo->setDisabled(true);
  }
  
  bool MainWindow::maybeSave() {
    if(isWindowModified()) {
      QMessageBox::StandardButton ret = QMessageBox::warning(this, "Application", "Project file has been modified.\nDo you want to save your changes?", QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel);
      if(ret == QMessageBox::Save) {
        if(actionSaveProject->isEnabled())
          return saveProject();
        else
          return saveProjectAs();
      } 
      else if(ret == QMessageBox::Cancel) 
        return false;
    }
    return true;
  }

  void MainWindow::openOptionsMenu(bool justSetOptions) {
    QSettings settings;
    OptionsDialog menu(this);
    menu.setAutoSave(settings.value("mainwindow/options/autosave", false).toBool());
    menu.setAutoSaveInterval(settings.value("mainwindow/options/autosaveinterval", 5).toInt());
    menu.setSaveStateVector(settings.value("mainwindow/options/savestatevector", false).toBool());
    menu.setCreateNewProjectOnStartup(settings.value("mainwindow/options/createnewprojectonstartup", true).toBool());
    menu.setMaxUndo(settings.value("mainwindow/options/maxundo", 100).toInt());
    menu.setShowFilters(settings.value("mainwindow/options/showfilters", true).toBool());
    menu.setShowHiddenItems(settings.value("mainwindow/options/showhiddenelements", false).toBool());
    bool oldShowHiddenElement=menu.getShowHiddenItems();
    menu.setShowEmptyParameters(settings.value("mainwindow/options/showemptyparameters", true).toBool());
    bool oldShowEmptyParameters=menu.getShowEmptyParameters();
    menu.setParameterView(static_cast<OptionsDialog::ParameterView>(settings.value("mainwindow/options/parameterview", static_cast<int>(OptionsDialog::ParameterView::onlyForCurrentElement)).toInt()));
    menu.setErrorLinkAction(static_cast<OptionsDialog::ErrorLinkAction>(settings.value("mainwindow/options/errorLinkAction", static_cast<int>(OptionsDialog::ErrorLinkAction::openElement)).toInt()));
    auto oldParameterView=menu.getParameterView();
    menu.setPlugins(settings.value("mainwindow/options/plugins", QString()).toString());
    menu.setDefaultEvaluator(settings.value("mainwindow/options/defaultevaluator", 0).toInt());

    QFile file(configPath+"mbsimxml.modulepath");
    if(file.exists()) {
      file.open(QIODevice::ReadOnly | QIODevice::Text);
      menu.setModulePath(file.readAll());
      file.close();
    }

    auto oldPlugins=menu.getPlugins();

    int res = 1;
    if(!justSetOptions)
      res = menu.exec();
    if(res == 1) {
      settings.setValue("mainwindow/options/autosave"                      , menu.getAutoSave());
      settings.setValue("mainwindow/options/autosaveinterval"              , menu.getAutoSaveInterval());
      settings.setValue("mainwindow/options/savestatevector"               , menu.getSaveStateVector());
      settings.setValue("mainwindow/options/createnewprojectonstartup"     , menu.getCreateNewProjectOnStartup());
      settings.setValue("mainwindow/options/maxundo"                       , menu.getMaxUndo());
      settings.setValue("mainwindow/options/showfilters"                   , menu.getShowFilters());
      settings.setValue("mainwindow/options/showhiddenelements"            , menu.getShowHiddenItems());
      settings.setValue("mainwindow/options/showemptyparameters"           , menu.getShowEmptyParameters());
      settings.setValue("mainwindow/options/parameterview"                 , static_cast<int>(menu.getParameterView()));
      settings.setValue("mainwindow/options/errorLinkAction"               , static_cast<int>(menu.getErrorLinkAction()));
      settings.setValue("mainwindow/options/plugins"                       , menu.getPlugins());
      settings.setValue("mainwindow/options/defaultevaluator"              , menu.getDefaultEvaluator());

      file.open(QIODevice::WriteOnly | QIODevice::Text);
      file.write(menu.getModulePath().toUtf8());
      file.close();

      bool autoSave = menu.getAutoSave();
      int autoSaveInterval = menu.getAutoSaveInterval();
      if(not(menu.getSaveStateVector())) 
        actionSaveStateVectorAs->setDisabled(true);
      if(autoSave)
        autoSaveTimer.start(autoSaveInterval*60000);
      else
        autoSaveTimer.stop();
      maxUndo = menu.getMaxUndo();

      bool showFilters = menu.getShowFilters();
      elementViewFilter->setVisible(showFilters);
      parameterViewFilter->setVisible(showFilters);

      if(menu.getShowHiddenItems()!=oldShowHiddenElement ||
         menu.getShowEmptyParameters()!=oldShowEmptyParameters ||
         menu.getParameterView()!=oldParameterView) {
        // this update the parameters (calls Parameter::updateValue())
        highlightElement(elementView->currentIndex());
        if(menu.getParameterView()==OptionsDialog::ParameterView::onlyForCurrentElement) updateParameterTreeOnlyForCurrentElement(elementView->currentIndex());
        if(menu.getParameterView()==OptionsDialog::ParameterView::all                  ) updateParameterTreeAll(false);
      }
      if(menu.getParameterView()!=oldParameterView) {
        dockParameterTree->setWindowTitle(
          menu.getParameterView()==OptionsDialog::ParameterView::onlyForCurrentElement ?
            "Parameter Tree (for selected element)" :
            "Parameter Tree (all parameters)"
        );
      }

      if(oldPlugins!=menu.getPlugins())
        QMessageBox::information(this, "Program restart required!",
          "The MBSimGUI plugin search path has changed.\nThis needs a restart of MBSimGUI to take effect.");
    }
  }

  void MainWindow::manageTemplates() {
    QDir configDir(configPath);
    if(not configDir.exists("templates"))
      configDir.mkdir("templates");
    QDesktopServices::openUrl(QUrl::fromLocalFile(configPath+"templates"));
  }

  void MainWindow::highlightObject(const string &ID) {
    currentID = ID;
    inlineOpenMBVMW->highlightObject(ID);
  }

  void MainWindow::highlightElement(const QModelIndex &current) {
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    auto *item = model->getItem(current)->getItemData();
    auto *embeditem = dynamic_cast<EmbedItemData*>(item);
    if(not embeditem) {
      auto *container = dynamic_cast<ContainerItemData*>(item);
      if(container) embeditem = container->getElement();
    }
    if(embeditem) {
      // highlight the current element in the 3D view
      auto *element = dynamic_cast<Element*>(item);
      if(element)
        highlightObject(element->getID());
      else
        highlightObject("");
    }
  }

  void MainWindow::updateParameterTreeOnlyForCurrentElement(QModelIndex current) {
    QSettings settings;
    auto parView = static_cast<OptionsDialog::ParameterView>(settings.value("mainwindow/options/parameterview", static_cast<int>(OptionsDialog::ParameterView::onlyForCurrentElement)).toInt());
    if(parView!=OptionsDialog::ParameterView::onlyForCurrentElement)
      return;
    auto showEmptyPars = settings.value("mainwindow/options/showemptyparameters", true).toBool();
    auto *emodel = static_cast<ElementTreeModel*>(elementView->model());

    auto *eleItem = emodel->getItem(current)->getItemData();
    auto *eleEmbedItem = dynamic_cast<EmbedItemData*>(eleItem);
    if(not eleEmbedItem) {
      auto *container = dynamic_cast<ContainerItemData*>(eleItem);
      if(container) eleEmbedItem = container->getElement();
    }
    if(eleEmbedItem) {
      // update parameter tree based on new current element
      auto *pmodel = static_cast<ParameterTreeModel*>(parameterView->model());

      // walk the tree before removal
      function<void(TreeItem *parItem)> walk1;
      walk1 = [&walk1](TreeItem *parItem) {
        // reset the modelindex stored in the model to invalid since we now change the modelindex
        parItem->getItemData()->setModelIndex(QModelIndex());

        for(int cNr=0; cNr<parItem->childCount(); ++cNr)
          walk1(parItem->child(cNr));
      };
      if(auto i = pmodel->getItem(QModelIndex())->child(0); i)
        walk1(i);

      pmodel->removeRow(pmodel->index(0,0).row(), QModelIndex());

      vector<EmbedItemData*> parents = eleEmbedItem->getEmbedItemParents();
      if(!parents.empty()) {
        pmodel->createParameterItem(parents[0]->getParameterEmbedItem());
        for(size_t i=0; i<parents.size()-1; i++)
          pmodel->createParameterItem(parents[i+1]->getParameterEmbedItem(),parents[i]->getParameterEmbedItem()->getModelIndex());
        pmodel->createParameterItem(eleEmbedItem->getParameterEmbedItem(),parents[parents.size()-1]->getParameterEmbedItem()->getModelIndex());
      }
      else
        pmodel->createParameterItem(eleEmbedItem->getParameterEmbedItem());
      
      if(!showEmptyPars) {
        auto parIndex = eleEmbedItem->getParameterEmbedItem()->getModelIndex();
        do {
          auto parItem = pmodel->getItem(parIndex);
          auto parametersIndex=static_cast<ParameterEmbedItem*>(parItem->getItemData())->getParameters()->getModelIndex();
          if(parItem->child(0)->childCount(getParameterView())==0)
            getParameterView()->setRowHidden(parametersIndex.row(), parametersIndex.parent(), true);
          if(parItem->childCount(getParameterView())==0)
            getParameterView()->setRowHidden(parIndex.row(), parIndex.parent(), true);
          parIndex = parIndex.parent();
        }
        while(parIndex.isValid());
      }
      parameterView->expandAll();
      parameterView->scrollToBottom();
    }
  }

  void MainWindow::updateParameterTreeAll(bool keepExpandState) {
    QSettings settings;
    auto parView = static_cast<OptionsDialog::ParameterView>(settings.value("mainwindow/options/parameterview", static_cast<int>(OptionsDialog::ParameterView::onlyForCurrentElement)).toInt());
    if(parView!=OptionsDialog::ParameterView::all)
      return;
    auto showEmptyPars = settings.value("mainwindow/options/showemptyparameters", true).toBool();
    auto *emodel = static_cast<ElementTreeModel*>(elementView->model());

    // update parameter tree (elements, and hence parameters, may have been added, removed or moved)
    auto *pmodel = static_cast<ParameterTreeModel*>(parameterView->model());

    // walk the tree before removal
    map<vector<QString>, bool> expandState;
    if(keepExpandState) {
      function<void(TreeItem *parItem, vector<QString> path)> walk1;
      walk1 = [&walk1, &expandState, this](TreeItem *parItem, vector<QString> path) {
        // save the current expand state of parameters
        path.emplace_back(parItem->getItemData()->getName());
        expandState.emplace(path, parameterView->isExpanded(parItem->getItemData()->getModelIndex()));
        // reset the modelindex stored in the model to invalid since we now change the modelindex
        parItem->getItemData()->setModelIndex(QModelIndex());

        for(int cNr=0; cNr<parItem->childCount(); ++cNr)
          walk1(parItem->child(cNr), path);
      };
      if(auto i = pmodel->getItem(QModelIndex())->child(0); i)
        walk1(i, {});
    }

    // remove all parameters
    pmodel->removeRow(pmodel->index(0,0).row(), QModelIndex());

    // build new parameters using all elements
    function<void(TreeItem *eleItem, QModelIndex parParentIndex, vector<QString> path)> walk2;
    walk2 = [&walk2,pmodel,showEmptyPars,&expandState,this, keepExpandState](TreeItem *eleItem, QModelIndex parParentIndex, vector<QString> path) {
      auto *localembeditem = dynamic_cast<EmbedItemData*>(eleItem->getItemData());
      QModelIndex parIndex;
      TreeItem* parItem { nullptr };
      if(localembeditem) {
        pmodel->createParameterItem(localembeditem->getParameterEmbedItem(), parParentIndex);
        parIndex = localembeditem->getParameterEmbedItem()->getModelIndex();
        parItem = pmodel->getItem(parIndex);
        path.emplace_back(parItem->getItemData()->getName());
      }
      else
        parIndex = parParentIndex;

      for(int cNr=0; cNr<eleItem->childCount(); ++cNr)
        walk2(eleItem->child(cNr), parIndex, path);

      if(localembeditem) {
        // set the expand state of a created parameter to the value of the old parameter or to true
        auto parEmbedIndex = parItem->getItemData()->getModelIndex();
        parameterView->setExpanded(parEmbedIndex, true);
        if(keepExpandState)
          if(auto it=expandState.find(path); it!=expandState.end())
            parameterView->setExpanded(parEmbedIndex, it->second);

        auto parametersIndex=static_cast<ParameterEmbedItem*>(parItem->getItemData())->getParameters()->getModelIndex();
        parameterView->setExpanded(parametersIndex, false);
        if(keepExpandState) {
          auto path2(path);
          path2.emplace_back("Parameters");
          if(auto it=expandState.find(path2); it!=expandState.end())
            parameterView->setExpanded(parametersIndex, it->second);
        }

        // hide empty parameters if requested by the user
        if(!showEmptyPars) {
          if(parItem->child(0)->childCount(getParameterView())==0)
            getParameterView()->setRowHidden(parametersIndex.row(), parametersIndex.parent(), true);
          if(parItem->childCount(getParameterView())==0)
            getParameterView()->setRowHidden(parIndex.row(), parIndex.parent(), true);
        }
      }
    };
    walk2(emodel->getItem(QModelIndex()), QModelIndex(), {});
  }

  void MainWindow::showElementContextMenu(const QModelIndex &current) {
    static QModelIndex lastCurrentIndex {};
    if(QApplication::keyboardModifiers()==Qt::NoModifier &&
       QApplication::mouseButtons()==Qt::LeftButton &&
       current==lastCurrentIndex) {
      elementView->setCurrentIndex(QModelIndex());
      lastCurrentIndex = QModelIndex();
      highlightObject("");
      return;
    }
    lastCurrentIndex = current;

    if(QApplication::mouseButtons()==Qt::RightButton) {
      TreeItemData *itemData = static_cast<ElementTreeModel*>(elementView->model())->getItem(current)->getItemData();
      QMenu *menu = itemData->createContextMenu();
      if(!menu)
        return;
      menu->exec(QCursor::pos());
      delete menu;
    }

    // when a element is selected -> select also the corresponding parameter (if all parameters are shown)
    QSettings settings;
    auto parView = static_cast<OptionsDialog::ParameterView>(settings.value("mainwindow/options/parameterview", static_cast<int>(OptionsDialog::ParameterView::onlyForCurrentElement)).toInt());
    if(parView==OptionsDialog::ParameterView::all) {
      auto *model = static_cast<ElementTreeModel*>(elementView->model());
      auto *itemData = model->getItem(current)->getItemData();
      if(auto *cont = dynamic_cast<ContainerItemData*>(itemData); cont)
        itemData = model->getItem(current.parent())->getItemData();
      if(auto *ele = dynamic_cast<EmbedItemData*>(itemData); ele)
        if(auto *par = ele->getParameterEmbedItem(); par)
          parameterView->setCurrentIndex(par->getModelIndex());
    }
  }

  void MainWindow::parameterViewClicked(const QModelIndex &current) {
    // when a parameter is selected -> select also the corresponding element (if all parameters are shown)
    QSettings settings;
    auto parView = static_cast<OptionsDialog::ParameterView>(settings.value("mainwindow/options/parameterview", static_cast<int>(OptionsDialog::ParameterView::onlyForCurrentElement)).toInt());
    if(parView==OptionsDialog::ParameterView::all) {
      auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
      auto *item = model->getItem(current)->getItemData();
      auto *par = static_cast<ParameterItem*>(item);
      if(par->getParent())
        elementView->setCurrentIndex(par->getParent()->getModelIndex());
    }

    if(QApplication::mouseButtons()==Qt::RightButton) {
      auto *item = dynamic_cast<ParameterItem*>(static_cast<ParameterTreeModel*>(parameterView->model())->getItem(current)->getItemData());
      QMenu *menu = item->createContextMenu();
      if(!menu)
        return;
      menu->exec(QCursor::pos());
      delete menu;
    }
  }

  void MainWindow::newProject() {
    QSettings settings;
    shared_ptr<Eval> eval;
    auto defaultEvalName = Evaluator::evaluators[settings.value("mainwindow/options/defaultevaluator", 0).toInt()];
    try {
      eval = Eval::createEvaluator(defaultEvalName);
    }
    catch(exception &ex) {
      QMessageBox::critical(this, "New project", (
        "MBSimGUI needs to be restarted to create a new project with the 'Default evaluator' '"+defaultEvalName+"'.\n"
        "\n"+
        "(the 'Default evaluator' can be changed in 'File/Settings/Default evaluator')\n"+
        "\n"+
        "See below why this restart is needed:\n"+
        "\n"+
        "\n"+
        ex.what()
      ).c_str());
      return;
    }

    if(maybeSave()) {
      undos.clear();
      sizeOfUndosSinceLastSave = 0;
      actionUndo->setDisabled(true);
      actionRedo->setDisabled(true);
      elementBuffer.first = nullptr;
      parameterBuffer.first = nullptr;
      QMainWindow::setWindowModified(false);
      setProcessActionsEnabled(true);
      setSimulateActionsEnabled(false);
      actionSave->setDisabled(true);
      actionSaveProject->setDisabled(true);
      actionSaveProjectAs->setEnabled(true);
      actionSaveTemplate->setEnabled(true);
      projectFile=(NO_FILENANE_PATH+NO_FILENAME).c_str();
      setWindowTitle((NO_FILENAME+"[*]").c_str());

      auto *pmodel = static_cast<ParameterTreeModel*>(parameterView->model());
      pmodel->removeRows(pmodel->index(0,0).row(), pmodel->rowCount(QModelIndex()), QModelIndex());

      auto *model = static_cast<ElementTreeModel*>(elementView->model());
      model->removeRows(model->index(0,0).row(), model->rowCount(QModelIndex()), QModelIndex());

      auto *fmodel = static_cast<FileTreeModel*>(fileView->model());
      fmodel->removeRows(fmodel->index(0,0).row(), fmodel->rowCount(QModelIndex()), QModelIndex());

      delete project;

      file.clear();
      idMap.clear();
      IDcounter = 0;

      doc = mbxmlparserNoVal->createDocument();

      project = new Project;
      project->setEvaluator(eval);
      project->createXMLElement(doc.get());
      E(doc->getDocumentElement())->setOriginalFilename(NO_FILENANE_PATH+NO_FILENAME);

      model->createProjectItem(project);

      elementView->selectionModel()->setCurrentIndex(project->getModelIndex(), QItemSelectionModel::ClearAndSelect);

      callViewAllAfterFileReloaded = true;
      updateParameterTreeAll(false);
      refresh();
    }
  }

  void MainWindow::newProjectFromTemplate() {
    QStringList list;
    QDir templatesDir(configPath+"templates");
    QFileInfoList fileInfoList;
    if(templatesDir.exists()) {
      fileInfoList = templatesDir.entryInfoList(QStringList("*.mbsx"));
      for(int i=0; i<fileInfoList.size(); i++)
	list << fileInfoList.at(i).baseName();
    }
    NewProjectFromTemplateDialog dialog(list,this);
    if(dialog.exec()) {
      auto file = fileInfoList.at(dialog.getSelectedRow()).absoluteFilePath();
      if(file.startsWith("//"))
        file.replace('/','\\'); // xerces-c is not able to parse files from network shares that begin with "//"
      loadProject(file,false);
      projectFile=(NO_FILENANE_PATH+NO_FILENAME).c_str();
      E(doc->getDocumentElement())->setOriginalFilename(NO_FILENANE_PATH+NO_FILENAME);
    }
  }

  void MainWindow::loadProject(const QString &fileName, bool updateRecent) {
    if(QFile::exists(fileName)) {
      undos.clear();
      sizeOfUndosSinceLastSave = 0;
      actionUndo->setDisabled(true);
      actionRedo->setDisabled(true);
      elementBuffer.first = nullptr;
      parameterBuffer.first = nullptr;
      QMainWindow::setWindowModified(false);
      setProcessActionsEnabled(true);
      setSimulateActionsEnabled(false);
      actionSave->setDisabled(false);
      actionSaveProject->setDisabled(false);
      actionSaveProjectAs->setEnabled(true);
      actionSaveTemplate->setEnabled(true);
      if(updateRecent) {
	projectFile = QDir::current().relativeFilePath(fileName);
	setWindowTitle(projectFile+"[*]");
	setCurrentProjectFile(fileName);
      } else {
	projectFile=(NO_FILENANE_PATH+NO_FILENAME).c_str();
	setWindowTitle((NO_FILENAME+"[*]").c_str());
      }

      try { 
        doc = mbxmlparserNoVal->parse(fileName.toStdString());
        if(!doc)
          throw runtime_error("Unable load or parse XML file: "+fileName.toStdString());
      }
      catch(const std::exception &ex) {
        mw->setErrorOccured();
        mw->statusBar()->showMessage(ex.what());
        cerr << ex.what() << endl;
        return;
      }
      catch(...) {
        mw->setErrorOccured();
        mw->statusBar()->showMessage("Unknown exception");
        cerr << "Unknown exception." << endl;
        return;
      }

      auto newProject = Embed<Project>::create(doc->getDocumentElement(),nullptr);
      
      // check if the new evaluator can be loaded (if it works it creates a evaluator which is deleted again
      // but this is OK since the expensive part is evaluator initialization not creation and initialization will happen anyway)
      DOMElement *ele = newProject->getXMLElement()->getFirstElementChild();
      string newEvalName;
      if(E(ele)->getTagName()==PV%"evaluator")
        newEvalName = X()%E(ele)->getFirstTextChild()->getData();
      else
        newEvalName = Evaluator::defaultEvaluator;
      try {
        Eval::createEvaluator(newEvalName); // just a dummy call to detect exceptions in createEvaluator early
      }
      catch(exception &ex) {
        delete newProject;
        QSettings settings;
        auto defaultEvalName = Evaluator::evaluators[settings.value("mainwindow/options/defaultevaluator", 0).toInt()];
        if(defaultEvalName == newEvalName) {
          QMessageBox::critical(this, "Load project", (
            "MBSimGUI needs to be restarted to load this project which uses the evaluator '" + newEvalName + "'.\n"
            "Either, start MBSimGUI directly with this project, or start a empty MBSimGUI and then load this project again.\n"
            "\n"
            "See below why this restart is needed:\n"
            "\n"
            "\n"+
            ex.what()
          ).c_str(), QMessageBox::Ok);
        }
        else {
          auto button = QMessageBox::critical(this, "Load project", (
            "MBSimGUI needs to be restarted to load this project which uses the evaluator '" + newEvalName + "'.\n"
            "Either, start MBSimGUI directly with this project, or switch the 'Default evaluator' to '"+newEvalName+
            "' now and start a empty MBSimGUI and then load this project again.\n"
            "Click the 'Apply' button to switch the 'Default evaluator' now to '"+newEvalName+"'.\n"
            "\n"
            "See below why this restart is needed:\n"
            "\n"
            "\n"+
            ex.what()
          ).c_str(), QMessageBox::Ok | QMessageBox::Apply);
          if(button == QMessageBox::Apply) {
            auto idx = std::distance(Evaluator::evaluators.begin(), std::find(Evaluator::evaluators.begin(), Evaluator::evaluators.end(), newEvalName));
            settings.setValue("mainwindow/options/defaultevaluator", static_cast<int>(idx));
          }
        }
        return;
      }

      auto *pmodel = static_cast<ParameterTreeModel*>(parameterView->model());
      pmodel->removeRows(pmodel->index(0,0).row(), pmodel->rowCount(QModelIndex()), QModelIndex());

      auto *model = static_cast<ElementTreeModel*>(elementView->model());
      model->removeRows(model->index(0,0).row(), model->rowCount(QModelIndex()), QModelIndex());

      auto *fmodel = static_cast<FileTreeModel*>(fileView->model());
      fmodel->removeRows(fmodel->index(0,0).row(), fmodel->rowCount(QModelIndex()), QModelIndex());

      delete project;

      file.clear();
      idMap.clear();
      IDcounter = 0;

      project = newProject;
      project->create();

      model->createProjectItem(project);

      elementView->selectionModel()->setCurrentIndex(project->getModelIndex(), QItemSelectionModel::ClearAndSelect);

      callViewAllAfterFileReloaded = true;
      updateParameterTreeAll(false);
      refresh();
    }
    else
      QMessageBox::warning(this, "Project load", "Project file " + fileName + " does not exist.");
  }

  void MainWindow::loadProject() {
    if(maybeSave()) {
      QString file=QFileDialog::getOpenFileName(this, "Open MBSim file", getProjectPath(), "MBSim files (*.mbsx);;XML files (*.xml);;All files (*.*)");
      if(file.startsWith("//"))
        file.replace('/','\\'); // xerces-c is not able to parse files from network shares that begin with "//"
      if(not file.isEmpty())
        loadProject(file);
    }
  }

  bool MainWindow::saveProjectAs() {
    QString file=QFileDialog::getSaveFileName(this, "Save MBSim file", getProjectPath(), "MBSim files (*.mbsx)");
    if(not(file.isEmpty())) {
      file = file.endsWith(".mbsx")?file:file+".mbsx";
      if(file.startsWith("//"))
        file.replace('/','\\'); // xerces-c is not able to parse files from network shares that begin with "//"
      doc->setDocumentURI(X()%file.toStdString());
      E(doc->getDocumentElement())->setOriginalFilename(file.toStdString());
      projectFile = QDir::current().relativeFilePath(file);
      setCurrentProjectFile(file);
      setWindowTitle(projectFile+"[*]");
      actionSave->setDisabled(false);
      actionSaveProject->setDisabled(false);
      bool ret = saveProject();
      if(getAutoRefresh()) refresh();
      return ret;
    }
    return false;
  }

  bool MainWindow::saveProject(const QString &fileName, bool modifyStatus, bool saveReferences) {
    string err;
    // Try to save project file
    QString fn = fileName.isEmpty() ? projectFile : fileName;
    try {
      DOMParser::serialize(doc.get(), fn.toStdString(), true);
      if(modifyStatus) {
        QMainWindow::setWindowModified(false);
        sizeOfUndosSinceLastSave = undos.size();
      }
    }
    catch(const DOMException &ex) {
      mw->setErrorOccured();
      err = X()%ex.getMessage();
      mw->statusBar()->showMessage(err.c_str());
      cerr << err << endl;
    }
    catch(const std::exception &ex) {
      mw->setErrorOccured();
      err = ex.what();
      mw->statusBar()->showMessage(err.c_str());
      cerr << err << endl;
    }
    catch(...) {
      mw->setErrorOccured();
      err = "Unknown error";
      mw->statusBar()->showMessage(err.c_str());
      cerr << err << endl;
    }
    if(not err.empty()) {
      QMessageBox::warning(nullptr, "Saving Project Failed",
        "Unable to save the project file\n"+
        fn+"\n"
        "(maybe due to file permission issues)\n"
        "\n"
        "Error message:\n"+
        err.c_str()
        );
      return false;
    }
    if(saveReferences) {
      // Try to save referenced files
      for(size_t i=0; i<file.size(); i++) {
        QString fn = file[i]->getFileInfo().absoluteFilePath();
        try {
          DOMParser::serialize(file[i]->getXMLDocument().get(), fn.toStdString(), true);
        }
        catch(const DOMException &ex) {
          mw->setErrorOccured();
          err = X()%ex.getMessage();
          mw->statusBar()->showMessage(err.c_str());
          cerr << err << endl;
        }
        catch(const std::exception &ex) {
          mw->setErrorOccured();
          err = ex.what();
          mw->statusBar()->showMessage(err.c_str());
          cerr << err << endl;
        }
        catch(...) {
          mw->setErrorOccured();
          err = "Unknown exception";
          mw->statusBar()->showMessage(err.c_str());
          cerr << err << endl;
        }
        if(not err.empty()) {
          QMessageBox::warning(nullptr, "Saving Referenced File Failed",
            "Unable to save the file\n"+
            fn+"\n"
            "which is referenced by the project.\n"
            "(maybe due to file permission issues)\n"
            "\n"
            "Error message:\n"+
            err.c_str()
            );
          return false;
        }
      }
    }
    // All files have been saved
    return true;
  }

  void MainWindow::saveProjectAsTemplate() {
    SaveProjectAsTemplateDialog dialog(this);
    if(dialog.exec()) {
      auto name = dialog.getName();
      if(not(name.isEmpty())) {
	QDir configDir(configPath);
	if(not configDir.exists("templates"))
	  configDir.mkdir("templates");
	QFileInfo file(configPath+"templates",name+".mbsx");
	bool write = true;
	if(file.exists()) {
	  auto button = QMessageBox::question(this, "Question", "A template name " + name + " already exits. Do you want to overwrite it?");
	  write = (button == QMessageBox::Yes);
	}
	if(write)
	  saveProject(file.absoluteFilePath(),false,false);
      }
    }
  }

  void MainWindow::selectSolver(Solver *solver) {
    updateUndos();
    DOMElement *ele = nullptr;
    auto *parameterFileItem = project->getSolver()->getParameterFileItem();
    DOMElement *embed = project->getSolver()->getEmbedXMLElement();
    if(parameterFileItem)
      ele = parameterFileItem->getXMLElement();
    else if(embed)
      ele = MBXMLUtils::E(embed)->getFirstElementChildNamed(MBXMLUtils::PV%"Parameter");
    QModelIndex pindex = project->getSolver()->getParameterEmbedItem()->getModelIndex();
    static_cast<ParameterTreeModel*>(parameterView->model())->removeRow(pindex.row(), pindex.parent());
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    model->removeRow(project->getSolver()->getModelIndex().row(), project->getModelIndex());
    if(project->getSolver()->getFileItem())
      E(embed)->removeAttribute("href");
    else
      project->getSolver()->removeXMLElement(false);
    project->setSolver(solver);
    model->createSolverItem(solver,project->getModelIndex());
    solver->createXMLElement(embed?embed:project->getXMLElement());
    solver->setEmbedXMLElement(embed);
    elementView->selectionModel()->setCurrentIndex(solver->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    if(ele) {
      solver->setParameterFileItem(parameterFileItem);
      solver->createParameters();
    }
    updateParameterTreeAll();
    openElementEditor(false);
  }

  // Create an new eval and fills its context with all parameters/imports which may influence item.
  // The context contains also all counterName variables where the count is set to 0 or 1 for 0-based or 1-based evaluators, respectively
  // Also a list of all parameter levels which may influence item is returned. This list contains for each parameter level:
  // - the XML representation of the parameters (paramEle)
  // - the counterName which is none empty if this parameter has a Array/Pattern with a counterName, else couterName is empty
  // - the unevaluated count string of the Array/Pattern
  // - the unevaluated onlyif string of the Array/Pattern
  vector<MainWindow::ParameterLevel> MainWindow::updateParameters(EmbedItemData *item, Parameter *lastParToUse, bool skipEvenLastParToUse,
                                                                  const std::vector<int>& count) {
    vector<ParameterLevel> parameterLevels;
    if(item) {
      vector<EmbedItemData*> parents = item->getEmbedItemParents();
      parents.emplace_back(item); // add the item itself to parents (to avoid code duplication for parents and item)
      // add parameters from top parameter level to buttom parameter level
      for(auto & parent : parents) {
        // all parameters
        shared_ptr<DOMDocument> doc=mbxmlparser->createDocument();
        doc->setDocumentURI(X()%D(this->doc)->getDocumentFilename().string());
        // add PV%"Parameter" only if really parameters exist
        DOMElement *eleP = D(doc)->createElement(PV%"Parameter");
        doc->insertBefore(eleP,nullptr);
        for(size_t j=0; j<parent->getNumberOfParameters(); j++) {
          auto par=parent->getParameter(j);
          if(skipEvenLastParToUse && par==lastParToUse)
            break;
          DOMNode *node = doc->importNode(par->getXMLElement(),true);
          eleP->insertBefore(node,nullptr);
          boost::filesystem::path orgFileName=E(par->getXMLElement())->getOriginalFilename();
          E(static_cast<DOMElement*>(node))->addEmbedData("MBXMLUtils_OriginalFilename", orgFileName.string());
          E(static_cast<DOMElement*>(node))->setOriginalElementLineNumber(E(eleP)->getLineNumber());
          if(par==lastParToUse)
            break;
        }
        try {
          D(doc)->validate();
          DOMElement *ele = doc->getDocumentElement();
          parameterLevels.emplace_back(doc, ele);

          // the embed count if its a embed
          string counterName = parent->getEmbedXMLElement()?E(parent->getEmbedXMLElement())->getAttribute("counterName"):"";
          garbageCollectOnIdle();
          if(not counterName.empty()) {
            Eval::Value countValue;
            if(parameterLevels.size()<=count.size())
              countValue=eval->create(static_cast<double>(count[parameterLevels.size()-1]+1));
            else
              countValue=eval->create(1.0);
            eval->convertIndex(countValue, false);
            eval->addParam(counterName, countValue);
            eval->addParam(counterName+"_count", eval->create(1.0));
            parameterLevels.back().counterName = counterName;
            parameterLevels.back().countStr = E(parent->getEmbedXMLElement())->getAttribute("count");
            parameterLevels.back().onlyIfStr = parent->getEmbedXMLElement() ? E(parent->getEmbedXMLElement())->getAttribute("onlyif") : "1";
          }
          else {
            parameterLevels.back().countStr = "1";
            parameterLevels.back().onlyIfStr = parent->getEmbedXMLElement() ? E(parent->getEmbedXMLElement())->getAttribute("onlyif") : "1";
          }

          eval->addParamSet(ele);
        }
        catch(const std::exception &error) {
          mw->setErrorOccured();
          mw->statusBar()->showMessage((string("An exception occurred in updateParameters: ") + error.what()).c_str());
          cerr << string("An exception occurred in updateParameters: ") + error.what() << endl;
        }
        catch(...) {
          mw->setErrorOccured();
          mw->statusBar()->showMessage("An unknown exception occurred in updateParameters.");
          cerr << "An unknown exception occurred in updateParameters." << endl;
        }
      }
    }
    return parameterLevels;
  }

  pair<vector<string>, map<vector<int>, MBXMLUtils::Eval::Value>> MainWindow::evaluateForAllArrayPattern(
    const vector<ParameterLevel> &parameterLevels, const std::string &code, xercesc::DOMElement *e,
    bool fullEval, bool skipRet, bool catchErrors, bool trackFirstLastCall,
    const std::function<void(const vector<string>&, const vector<int>&)> &preCodeFunc) {
    // helper to catch errors, print it to the statusBar and continue if catchErrors is true.
    // if catchErrors is false the exception is rethrown.
    #define CATCH(msg) \
      catch(exception &ex) { \
        if(catchErrors) { \
          auto exmsg = dynamic_cast<DOMEvalException*>(&ex) ? static_cast<DOMEvalException&>(ex).getMessage() : ex.what(); \
          mw->setErrorOccured(); \
          mw->statusBar()->showMessage(exmsg.c_str()); \
          std::cerr << msg << ": " << exmsg << std::endl; \
        } \
        else \
          throw; \
      } \
      catch(...) { \
        if(catchErrors) { \
          mw->setErrorOccured(); \
          mw->statusBar()->showMessage("Unknown exception"); \
          std::cerr << msg << ": Unknwon exception" << std::endl; \
        } \
        else \
          throw; \
      }

    // this is a lambda for the real body of this function.
    // it is written since it may be called twice if trackFirstLastCall is true, see below
    auto worker = [trackFirstLastCall, skipRet, preCodeFunc](const vector<ParameterLevel> &parameterLevels, const std::string &code, xercesc::DOMElement *e,
                     bool fullEval, bool catchErrors, int *lastCall) {
      // if lastCall is not nullptr and is negative this is the first call to worker which
      // just track how many time code will be evaluated without evaluating it
      bool trackLastCall = lastCall && *lastCall<0;

      vector<string> counterNames;
      for(auto &x : parameterLevels)
        if(!x.counterName.empty())
          counterNames.emplace_back(x.counterName);
      map<vector<int>, Eval::Value> values;

      // evaluate the code for all possible counter values (recursively)
      // save the evaluated counter name in a set to add only unique names
      vector<int> levels(counterNames.size());
      function<void(vector<MainWindow::ParameterLevel>::const_iterator, vector<MainWindow::ParameterLevel>::const_iterator,
                    int level, vector<int> levels)> walk;
      int callNumber = 0;
      walk=[&code, e, &walk, &values, fullEval, &callNumber, &lastCall, trackLastCall, catchErrors,
            trackFirstLastCall, &counterNames, skipRet, preCodeFunc]
              (vector<MainWindow::ParameterLevel>::const_iterator start, vector<MainWindow::ParameterLevel>::const_iterator end,
               int level, vector<int> levels) {
        Eval::Value count = mw->eval->create(1.0);
        if(!start->counterName.empty())
          try { count = mw->eval->stringToValue(start->countStr, e); }
          CATCH("Cannot evaluate Array/Pattern 'count' variable");
        int countInt = 1;
        try { countInt = mw->eval->cast<int>(count); }
        CATCH("The Array/Pattern 'count' variable is not of type int");
        for(int counterValue1Based=1; counterValue1Based<=countInt; ++counterValue1Based) {
          NewParamLevel newParamLevel(mw->eval);

          mw->garbageCollectOnIdle();
          if(!start->counterName.empty()) {
            // add counter parameter
            auto counterValue=mw->eval->create(static_cast<double>(counterValue1Based));
            mw->eval->convertIndex(counterValue, false);
            mw->eval->addParam(start->counterName, counterValue);
            mw->eval->addParam(start->counterName+"_count", count);
            levels[level] = mw->eval->cast<int>(counterValue);
          }
          // add local parameters
          try { mw->eval->addParamSet(start->paramEle); }
          CATCH("Failed to add parameters");
          // skip if onlyIf evaluates to false
          if(!start->onlyIfStr.empty()) {
            try {
              bool onlyIf = mw->eval->cast<int>(mw->eval->stringToValue(start->onlyIfStr,e));
              if(!onlyIf)
                continue;
            }
            CATCH("Failed to evaluate Array/Pattern 'onlyif' variable, not skipping this counter");
          }

          auto startNext=start;
          startNext++;
          if(startNext!=end)
            walk(startNext, end, !start->counterName.empty() ? level+1 : level, levels);
          else {
            callNumber++;
            if(trackLastCall)
              // only track the last call but do not evaluate code
              *lastCall=callNumber;
            else {
              if(trackFirstLastCall) {
                mw->eval->addParam("mbsimgui_firstCall", mw->eval->create(static_cast<double>(callNumber==1)));
                mw->eval->addParam("mbsimgui_lastCall", mw->eval->create(static_cast<double>(lastCall && *lastCall==callNumber)));
              }
              mw->eval->addParam("mbsimgui_counterNames", mw->eval->create(boost::algorithm::join(counterNames, ",")));
              vector<double> counts(levels.size());
              for(size_t i=0; i<levels.size(); ++i) counts[i]=levels[i];
              mw->eval->addParam("mbsimgui_counts", mw->eval->create(counts));

              if(preCodeFunc)
                preCodeFunc(counterNames, levels);
              // evaluate code
              bool ok=false;
              Eval::Value value;
              try { value = mw->eval->stringToValue(code,e,fullEval,skipRet); ok=true; }
              CATCH("Failed to evaluate parameter, adding a string value with the unevaluated code")
              if(!ok && catchErrors)
                value = mw->eval->create(code); // if eval failed we use the unevaluated code as value
              values.emplace(levels, value);
            }
          }
        }
      };
      walk(parameterLevels.begin(), parameterLevels.end(), 0, levels);
      return pair<vector<string>, map<vector<int>, MBXMLUtils::Eval::Value>>{counterNames, values};
    };

    if(!trackFirstLastCall)
      // track the first and last call was not requested -> just call the worker (once)
      return worker(parameterLevels, code, e, fullEval, catchErrors, nullptr);
    else {
      // track the first and last call was requested
      int lastCall = -1;
      // run worker with lastCall = -1 to track the last call (no evaluation of code is done)
      worker(parameterLevels, code, e, fullEval, catchErrors, &lastCall);
      // now call worker again and set a parameter to indicate the first and last call
      return worker(parameterLevels, code, e, fullEval, catchErrors, &lastCall);
    }
  }

  void MainWindow::saveDataAs() {
    QString dir = QFileDialog::getExistingDirectory (this, "Export simulation data", getProjectPath());
    if(dir != "") {
      QDir directory(dir);
      QMessageBox::StandardButton ret = QMessageBox::Ok;
      if(directory.count()>2)
        ret = QMessageBox::warning(this, tr("Application"), tr("Directory not empty. Overwrite existing files?"), QMessageBox::Ok | QMessageBox::Cancel);
      if(ret == QMessageBox::Ok) {
        QSettings settings;
        saveMBSimH5Data(dir+"/MBS.mbsh5");
        saveOpenMBVXMLData(dir+"/MBS.ombvx");
        saveOpenMBVH5Data(dir+"/MBS.ombvh5");
	saveLinearSystemAnalysis(dir+"/linear_system_analysis.h5");
	saveInputTable(dir+"/inputtable.asc");
	saveOutputTable(dir+"/outputtable.asc");
        if(settings.value("mainwindow/options/savestatevector", false).toBool())
          saveStateVector(dir+"/statevector.asc");
        saveStateTable(dir+"/statetable.asc");
      }
    }
  }

  void MainWindow::saveMBSimH5DataAs() {
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = model->index(0,0);
    QString fileBasename = static_cast<Project*>(model->getItem(index)->getItemData())->getDynamicSystemSolver()->getName();
    QString file=QFileDialog::getSaveFileName(this, "Export MBSim H5 file", getProjectDir().absoluteFilePath(fileBasename+".mbsh5"), "H5 files (*.mbsh5)");
    if(file!="") {
      saveMBSimH5Data(file);
    }
  }

  void MainWindow::saveMBSimH5Data(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    QFile::copy(QString::fromStdString(uniqueTempDir.string())+"/"+project->getDynamicSystemSolver()->getName()+".mbsh5",file);
  }

  void MainWindow::saveOpenMBVDataAs() {
    QString dir = QFileDialog::getExistingDirectory(this, "Export OpenMBV data", getProjectPath());
    if(dir != "") {
      QDir directory(dir);
      QMessageBox::StandardButton ret = QMessageBox::Ok;
      if(directory.count()>2)
        ret = QMessageBox::warning(this, tr("Application"), tr("Directory not empty. Overwrite existing files?"), QMessageBox::Ok | QMessageBox::Cancel);
      if(ret == QMessageBox::Ok) {
        saveOpenMBVXMLData(dir+"/MBS.ombvx");
        saveOpenMBVH5Data(dir+"/MBS.ombvh5");
      }
    }
  }

  void MainWindow::saveOpenMBVXMLData(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    if(auto fn=QString::fromStdString(uniqueTempDir.string())+"/"+project->getDynamicSystemSolver()->getName()+".ombvx"; QFile::exists(fn))
      QFile::copy(fn,file);
  }

  void MainWindow::saveOpenMBVH5Data(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    if(auto fn=QString::fromStdString(uniqueTempDir.string())+"/"+project->getDynamicSystemSolver()->getName()+".ombvh5"; QFile::exists(fn))
      QFile::copy(fn,file);
  }

  void MainWindow::saveStateVectorAs() {
    QString file=QFileDialog::getSaveFileName(this, "Export state vector", getProjectDir().absoluteFilePath("statevector.asc"), "ASCII files (*.asc)");
    if(file!="") {
      saveStateVector(file);
    }
  }

  void MainWindow::saveStateVector(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    QFile::copy((uniqueTempDir/"statevector.asc").string().c_str(),file);
  }

  void MainWindow::saveStateTableAs() {
    QString file=QFileDialog::getSaveFileName(this, "Export state table", getProjectDir().absoluteFilePath("statetable.asc"), "ASCII files (*.asc)");
    if(file!="") {
      saveStateTable(file);
    }
  }

  void MainWindow::saveStateTable(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    QFile::copy((uniqueTempDir/"statetable.asc").string().c_str(),file);
  }

  void MainWindow::saveLinearSystemAnalysisAs() {
    QString dir = QFileDialog::getExistingDirectory(this, "Export linear system analysis", getProjectPath());
    if(dir != "") {
      QDir directory(dir);
      QMessageBox::StandardButton ret = QMessageBox::Ok;
      if(directory.count()>2)
        ret = QMessageBox::warning(this, tr("Application"), tr("Directory not empty. Overwrite existing files?"), QMessageBox::Ok | QMessageBox::Cancel);
      if(ret == QMessageBox::Ok) {
	saveLinearSystemAnalysis(dir+"/linear_system_analysis.h5");
	saveInputTable(dir+"/inputtable.asc");
	saveOutputTable(dir+"/outputtable.asc");
      }
    }
  }

  void MainWindow::saveInputTable(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    QFile::copy((uniqueTempDir/"inputtable.asc").string().c_str(),file);
  }

  void MainWindow::saveOutputTable(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    QFile::copy((uniqueTempDir/"outputtable.asc").string().c_str(),file);
  }

  void MainWindow::saveLinearSystemAnalysis(const QString &file) {
    if(QFile::exists(file))
      QFile::remove(file);
    QFile::copy((uniqueTempDir/"linear_system_analysis.h5").string().c_str(),file);
  }

  void MainWindow::startProcessRefresh() {
    QStringList arg;
    arg.append("--stopafterfirststep");
    arg.append("--savestatetable");
    arg.append("--skipplot");

    // we print everything except status messages to stdout
    arg.append("--stdout"); arg.append(R"#(info~<span class="MBSIMGUI_INFO">~</span>~HTML)#");
    arg.append("--stdout"); arg.append(R"#(warn~<span class="MBSIMGUI_WARN">~</span>~HTML)#");
    *debugStreamFlag=echoView->debugEnabled(); // processRefresh is restarted if debugEnabled changes
    if(*debugStreamFlag) {
      arg.append("--stdout"); arg.append(R"#(debug~<span class="MBSIMGUI_DEBUG">~</span>~HTML)#");
    }
    arg.append("--stdout"); arg.append(R"#(error~<span class="MBSIMGUI_ERROR">~</span>~HTML)#");
    arg.append("--stdout"); arg.append(R"#(depr~<span class="MBSIMGUI_DEPRECATED">~</span>~HTML)#");
    // status message go to stderr
    arg.append("--stderr"); arg.append("status~~\n");

    // we change the current directory (see below) hence we need to add the current dir as modulePath
    arg.append("--modulePath");
    arg.append(QDir::currentPath());

    arg.append("--onlyLatestStdin"); // skip all input except the latest one
    arg.append("-"); // input stream mode of mbsimxml
    QString uniqueTempDir_ = QString::fromStdString(uniqueTempDir.string());
    processRefresh.setWorkingDirectory(uniqueTempDir_);
    processRefresh.start(QString::fromStdString((getInstallPath()/"bin"/"mbsimxml").string()), arg);
    refresh();
  }

  void MainWindow::refresh() {
    if(!this->doc)
      return;

    statusBar()->showMessage(tr("Refresh"));
    setSceneViewOutdated(true);

    shared_ptr<DOMDocument> doc=mbxmlparser->createDocument();
    doc->setDocumentURI(X()%D(this->doc)->getDocumentFilename().string());
    auto *newDocElement = static_cast<DOMElement*>(doc->importNode(this->doc->getDocumentElement(), true));
    doc->insertBefore(newDocElement, nullptr);

    project->processIDAndHref(newDocElement);

    // get dss XML element
    auto dssEle=newDocElement;
    if(E(dssEle)->getTagName()!=MBSIMXML%"MBSimProject")
      dssEle=E(dssEle)->getFirstElementChildNamed(MBSIMXML%"MBSimProject");
    if(auto x=E(dssEle)->getFirstElementChildNamed(MBSIM%"DynamicSystemSolver"); x==nullptr) {
      dssEle=E(dssEle)->getFirstElementChildNamed(PV%"Embed");
      dssEle=E(dssEle)->getFirstElementChildNamed(MBSIM%"DynamicSystemSolver");
    }
    else
      dssEle=x;

    // DO NOT ADAPT THE XML TREE IN A WAY THAT THE XPATH OF EXISTING ELEMENTS CHANGES!!!!!!!!!!!!!!!!!!!!

    // set output filename (for openmbv)
    E(dssEle)->setAttribute("name","MBS_tmp");

    // disable initial projection if requested
    if(solverInitialProj->isChecked()) {
      auto ip = E(dssEle)->getFirstElementChildNamed(MBSIM%"initialProjection");
      if(ip) {
        // remove all child text nodes (since we add "0" as data = text node)
        DOMNode *nNext;
        for(auto *n=ip->getFirstChild(); n; n=nNext) {
          nNext = n->getNextSibling();
          if(n->getNodeType()==DOMNode::TEXT_NODE || n->getNodeType()==DOMNode::CDATA_SECTION_NODE)
            ip->removeChild(n)->release();
        }
      }
      else {
        // if no initialProjection element exists we need to add it at the right position which is a bit complicated
        // due to many optional elements before initialProjection
        // -> we search the first preceding element up to a element which must exist (here environments)
        vector<FQN> preInitialProjectionElements {
          MBSIM%"environments",
          MBSIM%"smoothSolver",
          MBSIM%"constraintSolver",
          MBSIM%"impactSolver",
          MBSIM%"maximumNumberOfIterations",
          MBSIM%"highNumberOfIterations",
          MBSIM%"numericalJacobian",
          MBSIM%"stopIfNoConvergence",
          MBSIM%"projectionTolerance",
          MBSIM%"localSolverTolerance",
          MBSIM%"dynamicSystemSolverTolerance",
          MBSIM%"generalizedRelativePositionTolerance",
          MBSIM%"generalizedRelativeVelocityTolerance",
          MBSIM%"generalizedRelativeAccelerationTolerance",
          MBSIM%"generalizedForceTolerance",
          MBSIM%"generalizedImpulseTolerance",
          MBSIM%"generalizedRelativePositionCorrectionValue",
          MBSIM%"generalizedRelativeVelocityCorrectionValue",
          MBSIM%"inverseKinetics",
        };
        DOMElement *preEle = nullptr;
        for(auto preEleNameIt=preInitialProjectionElements.rbegin(); preEleNameIt!= preInitialProjectionElements.rend(); ++preEleNameIt) {
          preEle = E(dssEle)->getFirstElementChildNamed(*preEleNameIt);
          if(preEle)
            break;
        }
        ip = D(doc)->createElement( MBSIM%"initialProjection" );
        dssEle->insertBefore(ip, preEle->getNextElementSibling());
      }
      ip->insertBefore(doc->createTextNode(u"0"), nullptr);
    }

    // add the "Outdated" IvScreenAnnotation openmbv element (add as last element in <MBSimEnvironment>/<openMBVObject>)
    auto envEle = E(dssEle)->getFirstElementChildNamed(MBSIM%"environments");
    auto mbsimEnvEle = E(envEle)->getFirstElementChildNamed(MBSIM%"MBSimEnvironment");
    if(!mbsimEnvEle) {
      mbsimEnvEle = D(doc)->createElement(MBSIM%"MBSimEnvironment");
      envEle->insertBefore(mbsimEnvEle, nullptr);
      auto gravEle = D(doc)->createElement(MBSIM%"accelerationOfGravity");
      mbsimEnvEle->insertBefore(gravEle, nullptr);
      gravEle->insertBefore(doc->createTextNode(X()%eval->createSourceCode(vector<double>{0,0,0})), nullptr);
    }
    auto ombvObjEle = E(mbsimEnvEle)->getFirstElementChildNamed(MBSIM%"openMBVObject");
    if(!ombvObjEle) {
      ombvObjEle = D(doc)->createElement(MBSIM%"openMBVObject");
      mbsimEnvEle->insertBefore(ombvObjEle, nullptr);
    }
    auto outdatedGrp = D(doc)->createElement(OPENMBV%"Group");
    ombvObjEle->insertBefore(outdatedGrp, nullptr);
    E(outdatedGrp)->setAttribute("environment", 1);
    E(outdatedGrp)->setAttribute("name", "mbsimgui_outdated_group");
    auto outdatedEle = D(doc)->createElement(OPENMBV%"IvScreenAnnotation");
    outdatedGrp->insertBefore(outdatedEle, nullptr);
    E(outdatedEle)->setAttribute("name", "mbsimgui_outdated_annotation");
    auto scaleEle = D(doc)->createElement(OPENMBV%"scale1To1At");
    outdatedEle->insertBefore(scaleEle, nullptr);
    scaleEle->insertBefore(doc->createTextNode(X()%eval->createSourceCode(vector<double>{0,-1})), nullptr);
    auto ivContEle = D(doc)->createElement(OPENMBV%"ivContent");
    outdatedEle->insertBefore(ivContEle, nullptr);
    string ivStr=R"(#Inventor V2.0 ascii
DEF mbsimgui_outdated_switch Switch {
  whichChild -3
  Material {
    diffuseColor 0.8 0 0
  }
  Translation {
    translation 0 -0.99 0
  }
  Font {
    name "SANS:bold"
    size 20
  }
  Text2 {
    string "Outdated"
    justification CENTER
  }
  DEF mbsimgui_modelID Label {
    label "@modelID@"
  }
})";
    boost::replace_all(ivStr, "@modelID@", to_string(currentModelID));
    ivContEle->insertBefore(doc->createTextNode(X()%eval->createSourceCode(ivStr)), nullptr);

    clearEchoView("");
    echoView->updateOutput(true);
    string projectString;
    DOMParser::serializeToString(doc.get(), projectString);
    processRefresh.write(projectString.data(), projectString.size());
    processRefresh.write("\0", 1);
  }

  void MainWindow::startProcessSimulate(bool stopAfterFirstStep) {
    QStringList arg;
    QSettings settings;
    if(settings.value("mainwindow/options/savestatevector", false).toBool())
      arg.append("--savefinalstatevector");
    arg.append("--savestatetable");

    if(stopAfterFirstStep)
      arg.append("--stopafterfirststep");

    // we print everything except status messages to stdout
    arg.append("--stdout"); arg.append(R"#(info~<span class="MBSIMGUI_INFO">~</span>~HTML)#");
    arg.append("--stdout"); arg.append(R"#(warn~<span class="MBSIMGUI_WARN">~</span>~HTML)#");
    *debugStreamFlag=echoView->debugEnabled(); // processSimulate is restarted if debugEnabled changes
    if(*debugStreamFlag) {
      arg.append("--stdout"); arg.append(R"#(debug~<span class="MBSIMGUI_DEBUG">~</span>~HTML)#");
    }
    arg.append("--stdout"); arg.append(R"#(error~<span class="MBSIMGUI_ERROR">~</span>~HTML)#");
    arg.append("--stdout"); arg.append(R"#(depr~<span class="MBSIMGUI_DEPRECATED">~</span>~HTML)#");
    // status message go to stderr
    arg.append("--stderr"); arg.append("status~~\n");

    // we change the current directory (see below) hence we need to add the current dir as modulePath
    arg.append("--modulePath");
    arg.append(QDir::currentPath());

    arg.append("--onlyLatestStdin"); // skip all input except the latest one
    arg.append("-"); // input stream mode of mbsimxml
    QString uniqueTempDir_ = QString::fromStdString(uniqueTempDir.string());
    processSimulate.setWorkingDirectory(uniqueTempDir_);
    processSimulate.start(QString::fromStdString((getInstallPath()/"bin"/"mbsimxml").string()), arg);
  }

  void MainWindow::simulate() {
    //setProcessActionsEnabled(false);

    statusBar()->showMessage(tr("Simulate"));

    shared_ptr<DOMDocument> doc=mbxmlparser->createDocument();
    doc->setDocumentURI(X()%D(this->doc)->getDocumentFilename().string());
    auto *newDocElement = static_cast<DOMElement*>(doc->importNode(this->doc->getDocumentElement(), true));
    doc->insertBefore(newDocElement, nullptr);
    project->processIDAndHref(newDocElement);

    setSimulateActionsEnabled(true);

    clearEchoView("Running 'mbsimxml' to simulate the model:\n\n");

    string projectString;
    DOMParser::serializeToString(doc.get(), projectString);
    processSimulate.write(projectString.data(), projectString.size());
    processSimulate.write("\0", 1);
  }

  void MainWindow::openmbv() {
    QString name = (uniqueTempDir/(project->getDynamicSystemSolver()->getName()+".ombvh5").toStdString()).string().c_str();
    if(QFile::exists(name))
      QProcess::startDetached(QString::fromStdString((getInstallPath()/"bin"/"openmbv").string()), QStringList(name));
  }

  void MainWindow::h5plotserie() {
    QString name = (uniqueTempDir/(project->getDynamicSystemSolver()->getName()+".mbsh5").toStdString()).string().c_str();
    if(QFile::exists(name))
      QProcess::startDetached(QString::fromStdString((getInstallPath()/"bin"/"h5plotserie").string()), QStringList(name));
  }

  void MainWindow::linearSystemAnalysis() {
    QFileInfo fileInfo = QString::fromStdString((uniqueTempDir/"linear_system_analysis.h5").string());
    if(fileInfo.exists() and QFile::exists((uniqueTempDir/"statetable.asc").string().c_str())) {
      if(not lsa)
	lsa = new LinearSystemAnalysisDialog(fileInfo,this);
      lsa->show();
    }
  }

  void MainWindow::showStateTable() {
    QFileInfo fileInfo = QString::fromStdString((uniqueTempDir/"statetable.asc").string());
    if(fileInfo.exists()) {
      if(not st)
	st = new StateTableDialog(fileInfo,this);
      st->show();
    }
  }

  void MainWindow::selectElement(const string& ID, OpenMBVGUI::Object *obj) {
    static string lastID;
    if(!obj || lastID == ID) {
      highlightObject("");
      elementView->selectionModel()->clearCurrentIndex();
      inlineOpenMBVMW->getObjectList()->setCurrentItem(nullptr);
      lastID = "";
      return;
    }
    lastID = ID;

    Element *element = idMap[ID];
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    if(element) elementView->selectionModel()->setCurrentIndex(model->findItem(element,project->getDynamicSystemSolver()->getModelIndex()),QItemSelectionModel::ClearAndSelect);
  }

  void MainWindow::abstractViewFilterOptionsChanged() {
    QSettings settings;
    settings.setValue("mainwindow/filter/type", static_cast<int>(OpenMBVGUI::AbstractViewFilter::getFilterType()));
    settings.setValue("mainwindow/filter/casesensitivity", OpenMBVGUI::AbstractViewFilter::getCaseSensitive());
  }

  void MainWindow::relnotes() {
    QFile file(QString::fromStdString((getInstallPath()/"share"/"mbsim-env"/"RELEASENOTES.md").string()));
    if(file.open(QFile::ReadOnly)) {
      QTextStream out(&file);
      TextEditDialog dialog("Release notes","",true,this);
      dialog.enableSyntaxHighlighter("Markdown");
      dialog.setText(out.readAll());
      dialog.exec();
    }
  }

  void MainWindow::about() {
     QMessageBox::about(this, tr("About MBSimGUI"), (tr("<h1>MBSimGUI %1</h1><p>MBSimGUI is a graphical user interface for the multibody simulation software MBSim.</p>").arg(VERSION)
           + tr("<p>See <a href=\"https://www.mbsim-env.de\">MBSim-Environment</a> for more information.</p>"
             "<h2>Copyright</h2>"
             "<p>Copyright &copy; Martin Foerg <tt>&lt;martin.o.foerg@googlemail.com&gt;</tt><p/>"
             "<p>Licensed under the Lesser General Public License (see file COPYING).</p>"
             "<p>This is free software; see the source for copying conditions. There is NO warranty; not even for MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.</p>"
             "<h2>Dependencies:</h2>"
             "<pre>"
#include "../NOTICE"
             "</pre>"
             "<p>A special thanks to all authors of these projects.</p>"
     )));
  }

  void MainWindow::rebuildTree() {
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    auto *pmodel = static_cast<ParameterTreeModel*>(parameterView->model());
    auto *fmodel = static_cast<FileTreeModel*>(fileView->model());

    ElementView::Node root("Root",false,false);
    elementView->save(model->index(0,0),root);

    pmodel->removeRows(pmodel->index(0,0).row(), pmodel->rowCount(QModelIndex()), QModelIndex());
    model->removeRows(model->index(0,0).row(), model->rowCount(QModelIndex()), QModelIndex());
    fmodel->removeRows(fmodel->index(0,0).row(), fmodel->rowCount(QModelIndex()), QModelIndex());

    delete project;

    idMap.clear();
    IDcounter = 0;

    project=Embed<Project>::create(doc->getDocumentElement(),nullptr);
    project->create();

    model->createProjectItem(project);

    elementView->restore(model->index(0,0),root);

    updateParameterTreeAll();
  }

  void MainWindow::edit() {
    if(elementView->hasFocus())
      openElementEditor();
    else if(parameterView->hasFocus())
      openParameterEditor();
  }

  void MainWindow::undo() {
    elementBuffer.first = nullptr;
    parameterBuffer.first = nullptr;
    currentModelID--;
    auto modelIDLabel = static_cast<SoLabel*>(SoNode::getByName("mbsimgui_modelID"));
    if(modelIDLabel)
      setSceneViewOutdated(currentModelID != atoi(modelIDLabel->label.getValue().getString()));
    auto r = vector<shared_ptr<DOMDocument>>(1+file.size());
    r[0] = doc;
    for(int i=0; i<file.size(); i++)
      r[i+1] = file[i]->getXMLDocument();
    redos.push_back(r);
    auto u = undos.back();
    doc = u[0];
    file.resize(u.size()-1);
    for(int i=0; i<u.size()-1; i++)
      file[i] = new FileItemData(u[i+1]);
    undos.pop_back();
    rebuildTree();
    if(getAutoRefresh()) refresh();
    actionUndo->setDisabled(undos.empty());
    actionRedo->setEnabled(true);
    QMainWindow::setWindowModified(undos.size()!=sizeOfUndosSinceLastSave);
  }

  void MainWindow::redo() {
    currentModelID++;
    auto modelIDLabel = static_cast<SoLabel*>(SoNode::getByName("mbsimgui_modelID"));
    if(modelIDLabel)
      setSceneViewOutdated(currentModelID != atoi(modelIDLabel->label.getValue().getString()));
    auto u = vector<shared_ptr<DOMDocument>>(1+file.size());
    u[0] = doc;
    for(int i=0; i<file.size(); i++)
      u[i+1] = file[i]->getXMLDocument();
    undos.push_back(u);
    auto r = redos.back();
    doc = r[0];
    file.resize(r.size()-1);
    for(int i=0; i<r.size()-1; i++)
      file[i] = new FileItemData(r[i+1]);
    redos.pop_back();
    rebuildTree();
    if(getAutoRefresh()) refresh();
    actionRedo->setDisabled(redos.empty());
    actionUndo->setEnabled(true);
    QMainWindow::setWindowModified(undos.size()!=sizeOfUndosSinceLastSave);
  }

  void MainWindow::removeElement() {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    auto *element = dynamic_cast<Element*>(model->getItem(index)->getItemData());
    if(element and (not dynamic_cast<DynamicSystemSolver*>(element)) and (not dynamic_cast<InternalFrame*>(element))) {
      if(element == elementBuffer.first)
        elementBuffer.first = nullptr;
      QModelIndex pindex = element->getParameterEmbedItem()->getModelIndex();
      static_cast<ParameterTreeModel*>(parameterView->model())->removeRow(pindex.row(), pindex.parent());
      model->removeRow(index.row(), index.parent());
      element->removeXMLElement();
      element->getParent()->removeElement(element);
      updateReferences(element->getParent());
      if(getAutoRefresh()) refresh();
    }
  }

  void MainWindow::removeParameter() {
    updateUndos();
    auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
    QModelIndex index = parameterView->selectionModel()->currentIndex();
    auto *parameter = dynamic_cast<Parameter*>(model->getItem(index)->getItemData());
    if(parameter) {
      auto *parent = parameter->getParent();
      if(parameter == parameterBuffer.first)
        parameterBuffer.first = nullptr;
      DOMNode *ps = parameter->getXMLElement()->getPreviousSibling();
      if(ps and X()%ps->getNodeName()=="#text")
        parameter->getXMLElement()->getParentNode()->removeChild(ps);
      parameter->getXMLElement()->getParentNode()->removeChild(parameter->getXMLElement());
      parent->removeParameter(parameter);
      parent->maybeRemoveEmbedXMLElement();
      updateParameterReferences(parent);
      model->removeRow(index.row(), index.parent());
      if(getAutoRefresh()) refresh();
    }
  }

  void MainWindow::remove() {
    if(elementView->hasFocus())
      removeElement();
    else if(parameterView->hasFocus())
      removeParameter();
  }

  void MainWindow::copy(bool cut) {
    if(elementView->hasFocus())
      copyElement(cut);
    else if(parameterView->hasFocus())
      copyParameter(cut);
  }

  void MainWindow::paste() {
    if(elementView->hasFocus()) {
      auto *model = static_cast<ElementTreeModel*>(elementView->model());
      QModelIndex index = elementView->selectionModel()->currentIndex();
      ContainerItemData *item = dynamic_cast<FrameItemData*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Frame*>(getElementBuffer().first)) {
	createFrame(pasteElement(item->getElement(),getElementBuffer().first),item->getElement());
        return;
      }
      item = dynamic_cast<ContourItemData*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Contour*>(getElementBuffer().first)) {
	createContour(pasteElement(item->getElement(),getElementBuffer().first),item->getElement());
	return;
      }
      item = dynamic_cast<GroupItemData*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Group*>(getElementBuffer().first)) {
	createGroup(pasteElement(item->getElement(),getElementBuffer().first),item->getElement());
	return;
      }
      item = dynamic_cast<ObjectItemData*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Object*>(getElementBuffer().first)) {
	createObject(pasteElement(item->getElement(),getElementBuffer().first),item->getElement());
	return;
      }
      item = dynamic_cast<LinkItemData*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Link*>(getElementBuffer().first)) {
	createLink(pasteElement(item->getElement(),getElementBuffer().first),item->getElement());
	return;
      }
      item = dynamic_cast<ConstraintItemData*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Constraint*>(getElementBuffer().first)) {
	createConstraint(pasteElement(item->getElement(),getElementBuffer().first),item->getElement());
	return;
      }
      item = dynamic_cast<ObserverItemData*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Observer*>(getElementBuffer().first)) {
	createObserver(pasteElement(item->getElement(),getElementBuffer().first),item->getElement());
	return;
      }
    }
    else if(parameterView->hasFocus()) {
      auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
      QModelIndex index = parameterView->selectionModel()->currentIndex();
      auto *item = dynamic_cast<Parameters*>(model->getItem(index)->getItemData());
      if(item and dynamic_cast<Parameter*>(getParameterBuffer().first) and not dynamic_cast<InternalFrame*>(item->getParent()))
        pasteParameter(item->getParent(),getParameterBuffer().first);
    }
  }

  void MainWindow::move(bool up) {
    if(elementView->hasFocus()) {
      auto *model = static_cast<ElementTreeModel*>(elementView->model());
      QModelIndex index = elementView->selectionModel()->currentIndex();
      auto *frame = dynamic_cast<Frame*>(model->getItem(index)->getItemData());
      if(frame and (not dynamic_cast<InternalFrame*>(frame)) and (up?(frame->getParent()->getIndexOfFrame(frame)>1):(frame->getParent()->getIndexOfFrame(frame)<frame->getParent()->getNumberOfFrames()-1))) {
        moveFrame(up);
        return;
      }
      auto *contour = dynamic_cast<Contour*>(model->getItem(index)->getItemData());
      if(contour and (up?(contour->getParent()->getIndexOfContour(contour)>0):(contour->getParent()->getIndexOfContour(contour)<contour->getParent()->getNumberOfContours()-1))) {
        moveContour(up);
        return;
      }
      auto *group = dynamic_cast<Group*>(model->getItem(index)->getItemData());
      if(group and (up?(group->getParent()->getIndexOfGroup(group)>0):(group->getParent()->getIndexOfGroup(group)<group->getParent()->getNumberOfGroups()-1))) {
        moveGroup(up);
        return;
      }
      auto *object = dynamic_cast<Object*>(model->getItem(index)->getItemData());
      if(object and (up?(object->getParent()->getIndexOfObject(object)>0):(object->getParent()->getIndexOfObject(object)<object->getParent()->getNumberOfObjects()-1))) {
        moveObject(up);
        return;
      }
      auto *link = dynamic_cast<Link*>(model->getItem(index)->getItemData());
      if(link and (up?(link->getParent()->getIndexOfLink(link)>0):(link->getParent()->getIndexOfLink(link)<link->getParent()->getNumberOfLinks()-1))) {
        moveLink(up);
        return;
      }
      auto *constraint = dynamic_cast<Constraint*>(model->getItem(index)->getItemData());
      if(constraint and (up?(constraint->getParent()->getIndexOfConstraint(constraint)>0):(constraint->getParent()->getIndexOfConstraint(constraint)<constraint->getParent()->getNumberOfConstraints()-1))) {
        moveConstraint(up);
        return;
      }
      auto *observer = dynamic_cast<Observer*>(model->getItem(index)->getItemData());
      if(observer and (up?(observer->getParent()->getIndexOfObserver(observer)>0):(observer->getParent()->getIndexOfObserver(observer)<observer->getParent()->getNumberOfObservers()-1))) {
        moveObserver(up);
        return;
      }
    }
    else if(parameterView->hasFocus()) {
      auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
      QModelIndex index = parameterView->selectionModel()->currentIndex();
      auto *parameter = dynamic_cast<Parameter*>(model->getItem(index)->getItemData());
      if(parameter and (up?(parameter->getParent()->getIndexOfParameter(parameter)>0):(parameter->getParent()->getIndexOfParameter(parameter)<parameter->getParent()->getNumberOfParameters()-1)))
        moveParameter(up);
    }
  }

  void MainWindow::copyElement(bool cut) {
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    auto *element = dynamic_cast<Element*>(model->getItem(index)->getItemData());
    if(element and (not dynamic_cast<DynamicSystemSolver*>(element)) and (not dynamic_cast<InternalFrame*>(element)))
      elementBuffer = make_pair(element,cut);
  }

  void MainWindow::copyParameter(bool cut) {
    auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
    QModelIndex index = parameterView->selectionModel()->currentIndex();
    auto *parameter = dynamic_cast<Parameter*>(model->getItem(index)->getItemData());
    if(parameter)
      parameterBuffer = make_pair(parameter,cut);
  }

  void MainWindow::moveParameter(bool up) {
    updateUndos();
    auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
    QModelIndex index = parameterView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *parameter = static_cast<Parameter*>(model->getItem(index)->getItemData());
    int i = parameter->getParent()->getIndexOfParameter(parameter);
    int j = up?i-1:i+1;
    DOMElement *tmp = up?parameter->getXMLElement()->getPreviousElementSibling():parameter->getXMLElement()->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = parameter->getXMLElement()->getParentNode();
    DOMNode *ps = parameter->getXMLElement()->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    DOMNode *ele = parent->removeChild(parameter->getXMLElement());
    parent->insertBefore(ele,tmp);
    parameter->getParent()->setParameter(parameter->getParent()->getParameter(j),i);
    parameter->getParent()->setParameter(parameter,j);
    model->removeRows(0,parameter->getParent()->getNumberOfParameters(),parentIndex);
    for(int i=0; i<parameter->getParent()->getNumberOfParameters(); i++)
      model->createParameterItem(parameter->getParent()->getParameter(i),parentIndex);
    parameterView->setCurrentIndex(parameter->getParent()->getParameter(j)->getModelIndex());
    updateParameterReferences(parameter->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::moveFrame(bool up) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *frame = static_cast<Frame*>(model->getItem(index)->getItemData());
    int i = frame->getParent()->getIndexOfFrame(frame);
    int j = up?i-1:i+1;
    DOMElement *ele = static_cast<DOMElement*>(frame->getEmbedXMLElement()?frame->getEmbedXMLElement():frame->getXMLElement());
    DOMElement *tmp = up?ele->getPreviousElementSibling():ele->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = ele->getParentNode();
    DOMNode *ps = ele->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    parent->removeChild(ele);
    parent->insertBefore(ele,tmp);
    frame->getParent()->setFrame(frame->getParent()->getFrame(j),i);
    frame->getParent()->setFrame(frame,j);
    model->removeRows(0,frame->getParent()->getNumberOfFrames(),parentIndex);
    for(int i=0; i<frame->getParent()->getNumberOfFrames(); i++)
      model->createFrameItem(frame->getParent()->getFrame(i),parentIndex);
    elementView->setCurrentIndex(frame->getParent()->getFrame(j)->getModelIndex());
    updateReferences(frame->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::moveContour(bool up) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *contour = static_cast<Contour*>(model->getItem(index)->getItemData());
    int i = contour->getParent()->getIndexOfContour(contour);
    int j = up?i-1:i+1;
    DOMElement *ele = static_cast<DOMElement*>(contour->getEmbedXMLElement()?contour->getEmbedXMLElement():contour->getXMLElement());
    DOMElement *tmp = up?ele->getPreviousElementSibling():ele->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = ele->getParentNode();
    DOMNode *ps = ele->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    parent->removeChild(ele);
    parent->insertBefore(ele,tmp);
    contour->getParent()->setContour(contour->getParent()->getContour(j),i);
    contour->getParent()->setContour(contour,j);
    model->removeRows(0,contour->getParent()->getNumberOfContours(),parentIndex);
    for(int i=0; i<contour->getParent()->getNumberOfContours(); i++)
      model->createContourItem(contour->getParent()->getContour(i),parentIndex);
    elementView->setCurrentIndex(contour->getParent()->getContour(j)->getModelIndex());
    updateReferences(contour->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::moveGroup(bool up) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *group = static_cast<Group*>(model->getItem(index)->getItemData());
    int i = group->getParent()->getIndexOfGroup(group);
    int j = up?i-1:i+1;
    DOMElement *ele = static_cast<DOMElement*>(group->getEmbedXMLElement()?group->getEmbedXMLElement():group->getXMLElement());
    DOMElement *tmp = up?ele->getPreviousElementSibling():ele->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = ele->getParentNode();
    DOMNode *ps = ele->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    parent->removeChild(ele);
    parent->insertBefore(ele,tmp);
    group->getParent()->setGroup(group->getParent()->getGroup(j),i);
    group->getParent()->setGroup(group,j);
    model->removeRows(0,group->getParent()->getNumberOfGroups(),parentIndex);
    for(int i=0; i<group->getParent()->getNumberOfGroups(); i++)
      model->createGroupItem(group->getParent()->getGroup(i),parentIndex);
    elementView->setCurrentIndex(group->getParent()->getGroup(j)->getModelIndex());
    updateReferences(group->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::moveObject(bool up) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *object = static_cast<Object*>(model->getItem(index)->getItemData());
    int i = object->getParent()->getIndexOfObject(object);
    int j = up?i-1:i+1;
    DOMElement *ele = static_cast<DOMElement*>(object->getEmbedXMLElement()?object->getEmbedXMLElement():object->getXMLElement());
    DOMElement *tmp = up?ele->getPreviousElementSibling():ele->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = ele->getParentNode();
    DOMNode *ps = ele->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    parent->removeChild(ele);
    parent->insertBefore(ele,tmp);
    object->getParent()->setObject(object->getParent()->getObject(j),i);
    object->getParent()->setObject(object,j);
    model->removeRows(0,object->getParent()->getNumberOfObjects(),parentIndex);
    for(int i=0; i<object->getParent()->getNumberOfObjects(); i++)
      model->createObjectItem(object->getParent()->getObject(i),parentIndex);
    elementView->setCurrentIndex(object->getParent()->getObject(j)->getModelIndex());
    updateReferences(object->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::moveLink(bool up) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *link = static_cast<Link*>(model->getItem(index)->getItemData());
    int i = link->getParent()->getIndexOfLink(link);
    int j = up?i-1:i+1;
    DOMElement *ele = static_cast<DOMElement*>(link->getEmbedXMLElement()?link->getEmbedXMLElement():link->getXMLElement());
    DOMElement *tmp = up?ele->getPreviousElementSibling():ele->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = ele->getParentNode();
    DOMNode *ps = ele->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    parent->removeChild(ele);
    parent->insertBefore(ele,tmp);
    link->getParent()->setLink(link->getParent()->getLink(j),i);
    link->getParent()->setLink(link,j);
    model->removeRows(0,link->getParent()->getNumberOfLinks(),parentIndex);
    for(int i=0; i<link->getParent()->getNumberOfLinks(); i++)
      model->createLinkItem(link->getParent()->getLink(i),parentIndex);
    elementView->setCurrentIndex(link->getParent()->getLink(j)->getModelIndex());
    updateReferences(link->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::moveConstraint(bool up) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *constraint = static_cast<Constraint*>(model->getItem(index)->getItemData());
    int i = constraint->getParent()->getIndexOfConstraint(constraint);
    int j = up?i-1:i+1;
    DOMElement *ele = static_cast<DOMElement*>(constraint->getEmbedXMLElement()?constraint->getEmbedXMLElement():constraint->getXMLElement());
    DOMElement *tmp = up?ele->getPreviousElementSibling():ele->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = ele->getParentNode();
    DOMNode *ps = ele->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    parent->removeChild(ele);
    parent->insertBefore(ele,tmp);
    constraint->getParent()->setConstraint(constraint->getParent()->getConstraint(j),i);
    constraint->getParent()->setConstraint(constraint,j);
    model->removeRows(0,constraint->getParent()->getNumberOfConstraints(),parentIndex);
    for(int i=0; i<constraint->getParent()->getNumberOfConstraints(); i++)
      model->createConstraintItem(constraint->getParent()->getConstraint(i),parentIndex);
    elementView->setCurrentIndex(constraint->getParent()->getConstraint(j)->getModelIndex());
    updateReferences(constraint->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::moveObserver(bool up) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    QModelIndex parentIndex = index.parent();
    auto *observer = static_cast<Observer*>(model->getItem(index)->getItemData());
    int i = observer->getParent()->getIndexOfObserver(observer);
    int j = up?i-1:i+1;
    DOMElement *ele = static_cast<DOMElement*>(observer->getEmbedXMLElement()?observer->getEmbedXMLElement():observer->getXMLElement());
    DOMElement *tmp = up?ele->getPreviousElementSibling():ele->getNextElementSibling()->getNextElementSibling();
    DOMNode *parent = ele->getParentNode();
    DOMNode *ps = ele->getPreviousSibling();
    if(ps and X()%ps->getNodeName()=="#text")
      parent->removeChild(ps);
    parent->removeChild(ele);
    parent->insertBefore(ele,tmp);
    observer->getParent()->setObserver(observer->getParent()->getObserver(j),i);
    observer->getParent()->setObserver(observer,j);
    model->removeRows(0,observer->getParent()->getNumberOfObservers(),parentIndex);
    for(int i=0; i<observer->getParent()->getNumberOfObservers(); i++)
      model->createObserverItem(observer->getParent()->getObserver(i),parentIndex);
    elementView->setCurrentIndex(observer->getParent()->getObserver(j)->getModelIndex());
    updateReferences(observer->getParent());
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::exportElement(const QString &title) {
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    auto index = elementView->selectionModel()->currentIndex();
    auto *item = static_cast<EmbedItemData*>(model->getItem(index)->getItemData());
    SaveModelDialog dialog(title, getProjectDir().absoluteFilePath(item->getName()+".mbsmx"),item->getNumberOfParameters());
    int result = dialog.exec();
    if(result) {
      if(not dialog.getModelFileName().isEmpty()) {
	QMessageBox::StandardButton ret = QMessageBox::Yes;
	if(QFileInfo::exists(dialog.getModelFileName()))
	  ret = QMessageBox::question(this, "Replace file", "A file named " + dialog.getModelFileName() + " already exists. Do you want to replace it?", QMessageBox::Yes | QMessageBox::No);
	if(ret == QMessageBox::Yes) {
	  auto doc = mbxmlparserNoVal->createDocument();
	  DOMNode *node = doc->importNode(item->getXMLElement(),true);
	  doc->insertBefore(node,nullptr);
          DOMParser::serialize(doc.get(), dialog.getModelFileName().toStdString(), true);
	}
      }
      if(item->getNumberOfParameters() and not dialog.getParameterFileName().isEmpty()) {
	QMessageBox::StandardButton ret = QMessageBox::Yes;
	if(QFileInfo::exists(dialog.getParameterFileName()))
	  ret = QMessageBox::question(this, "Replace file", "A file named " + dialog.getParameterFileName() + " already exists. Do you want to replace it?", QMessageBox::Yes | QMessageBox::No);
	if(ret == QMessageBox::Yes) {
	  auto doc = mbxmlparserNoVal->createDocument();
	  DOMNode *node = doc->importNode(item->getParameter(0)->getXMLElement()->getParentNode(),true);
	  doc->insertBefore(node,nullptr);
          DOMParser::serialize(doc.get(), dialog.getParameterFileName().toStdString(), true);
	}
      }
    }
  }

  void MainWindow::enableElement(bool enable) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    QModelIndex index = elementView->selectionModel()->currentIndex();
    auto *element = static_cast<Element*>(model->getItem(index)->getItemData());
    DOMElement *embedNode = element->getEmbedXMLElement();
    if(enable) {
      E(embedNode)->removeAttribute("onlyif");
    }
    else {
      if(not embedNode)
        embedNode = element->createEmbedXMLElement();
      E(embedNode)->setAttribute("onlyif","0");
    }
    element->maybeRemoveEmbedXMLElement();
    element->updateName();
    elementViewFilter->updateItem(index,true);
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::exportParameters() {
    auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
    auto index = parameterView->selectionModel()->currentIndex();
    auto *parameterEmbedItem = static_cast<Parameters*>(model->getItem(index)->getItemData());
    SaveParameterDialog dialog(getProjectDir().absoluteFilePath(parameterEmbedItem->getParent()->getName()+".mbspx"));
    int result = dialog.exec();
    if(result and not dialog.getParameterFileName().isEmpty()) {
      QMessageBox::StandardButton ret = QMessageBox::Yes;
      if(QFileInfo::exists(dialog.getParameterFileName()))
	ret = QMessageBox::question(this, "Replace file", "A file named " + dialog.getParameterFileName() + " already exists. Do you want to replace it?", QMessageBox::Yes | QMessageBox::No);
      if(ret == QMessageBox::Yes) {
	auto doc = mbxmlparserNoVal->createDocument();
	DOMNode *node = doc->importNode(parameterEmbedItem->getParent()->getEmbedXMLElement()->getFirstElementChild(),true);
	doc->insertBefore(node,nullptr);
        DOMParser::serialize(doc.get(), dialog.getParameterFileName().toStdString(), true);
      }
    }
  }

  void MainWindow::updateNames(EmbedItemData *parent) {
    auto *dedicatedParent = parent->getDedicatedItem();
    auto *fileItem = dedicatedParent->getFileItem();
    if(fileItem) {
      for(int i=0; i<fileItem->getNumberOfReferences(); i++) {
        if(fileItem->getFileReference(i)!=dedicatedParent)
          fileItem->getFileReference(i)->updateNames();
      }
    }
  }

  void MainWindow::updateValues(EmbedItemData *parent) {
    auto *dedicatedParent = parent->getDedicatedItem();
    auto *fileItem = dedicatedParent->getFileItem();
    if(fileItem) {
      for(int i=0; i<fileItem->getNumberOfReferences(); i++) {
        if(fileItem->getFileReference(i)!=dedicatedParent) {
          fileItem->getFileReference(i)->updateValues();
          fileItem->getFileReference(i)->updateNames();
	}
      }
    }
    fileItem = parent->getParameterFileItem();
    if(fileItem) {
      for(int i=0; i<fileItem->getNumberOfReferences(); i++) {
        if(fileItem->getFileReference(i)!=parent)
          fileItem->getFileReference(i)->updateValues();
      }
    }
  }

  void MainWindow::updateReferences(EmbedItemData *parent) {
    auto *dedicatedParent = parent->getDedicatedItem();
    auto *fileItem = dedicatedParent->getFileItem();
    if(fileItem) {
      for(int i=0; i<fileItem->getNumberOfReferences(); i++) {
        if(fileItem->getFileReference(i)!=dedicatedParent) {
          fileItem->getFileReference(i)->setXMLElement(dedicatedParent->getXMLElement());
          fileItem->getFileReference(i)->clear();
          auto *model = static_cast<ElementTreeModel*>(elementView->model());
	  QModelIndex index = model->findItem(fileItem->getFileReference(i),project->getModelIndex());
          model->removeRows(0,model->rowCount(index),index);
          fileItem->getFileReference(i)->create();
          model->updateElementItem(static_cast<Element*>(fileItem->getFileReference(i)));
        }
      }
      updateParameterTreeAll();
    }
  }

  void MainWindow::updateParameterReferences(EmbedItemData *parent) {
    auto *element = dynamic_cast<Element*>(parent);
    if(element and element->getParent()) {
      auto *dedicatedParent = element->getParent()->getDedicatedItem();
      auto *fileItem = dedicatedParent->getFileItem();
      if(fileItem) {
	for(int i=0; i<fileItem->getNumberOfReferences(); i++) {
	  if(fileItem->getFileReference(i)!=dedicatedParent) {
	    fileItem->getFileReference(i)->clear();
	    auto *model = static_cast<ElementTreeModel*>(elementView->model());
	    QModelIndex index = model->findItem(fileItem->getFileReference(i),project->getModelIndex());
	    model->removeRows(0,model->rowCount(index),index);
	    fileItem->getFileReference(i)->create();
	    model->updateElementItem(static_cast<Element*>(fileItem->getFileReference(i)));
	  }
	}
        updateParameterTreeAll();
      }
    }
    auto* fileItem = parent->getDedicatedParameterFileItem();
    fileItem = parent->getParameterFileItem();
    if(fileItem) {
      for(int i=0; i<fileItem->getNumberOfReferences(); i++) {
        if(fileItem->getFileReference(i)!=parent) {
          fileItem->getFileReference(i)->clearParameters();
          fileItem->getFileReference(i)->createParameters();
        }
      }
    }
  }

  void MainWindow::addFrame(Frame *frame, Element *parent) {
    updateUndos();
    QModelIndex index = elementView->selectionModel()->currentIndex();
    parent->addFrame(frame);
    frame->createXMLElement(parent->getXMLFrames());
    static_cast<ElementTreeModel*>(elementView->model())->createFrameItem(frame,index);
    updateReferences(parent);
    elementView->selectionModel()->setCurrentIndex(frame->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openElementEditor(false);
  }

  void MainWindow::addContour(Contour *contour, Element *parent) {
    updateUndos();
    QModelIndex index = elementView->selectionModel()->currentIndex();
    parent->addContour(contour);
    contour->createXMLElement(parent->getXMLContours());
    static_cast<ElementTreeModel*>(elementView->model())->createContourItem(contour,index);
    updateReferences(parent);
    elementView->selectionModel()->setCurrentIndex(contour->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openElementEditor(false);
  }

  void MainWindow::addGroup(Group *group, Element *parent) {
    updateUndos();
    QModelIndex index = elementView->selectionModel()->currentIndex();
    parent->addGroup(group);
    group->createXMLElement(parent->getXMLGroups());
    static_cast<ElementTreeModel*>(elementView->model())->createGroupItem(group,index);
    updateReferences(parent);
    elementView->selectionModel()->setCurrentIndex(group->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openElementEditor(false);
  }

  void MainWindow::addObject(Object *object, Element *parent) {
    updateUndos();
    QModelIndex index = elementView->selectionModel()->currentIndex();
    parent->addObject(object);
    object->createXMLElement(parent->getXMLObjects());
    static_cast<ElementTreeModel*>(elementView->model())->createObjectItem(object,index);
    updateReferences(parent);
    elementView->selectionModel()->setCurrentIndex(object->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openElementEditor(false);
  }

  void MainWindow::addLink(Link *link, Element *parent) {
    updateUndos();
    QModelIndex index = elementView->selectionModel()->currentIndex();
    parent->addLink(link);
    link->createXMLElement(parent->getXMLLinks());
    static_cast<ElementTreeModel*>(elementView->model())->createLinkItem(link,index);
    updateReferences(parent);
    elementView->selectionModel()->setCurrentIndex(link->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openElementEditor(false);
  }

  void MainWindow::addConstraint(Constraint *constraint, Element *parent) {
    updateUndos();
    QModelIndex index = elementView->selectionModel()->currentIndex();
    parent->addConstraint(constraint);
    constraint->createXMLElement(parent->getXMLConstraints());
    static_cast<ElementTreeModel*>(elementView->model())->createConstraintItem(constraint,index);
    updateReferences(parent);
    elementView->selectionModel()->setCurrentIndex(constraint->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openElementEditor(false);
  }

  void MainWindow::addObserver(Observer *observer, Element *parent) {
    updateUndos();
    QModelIndex index = elementView->selectionModel()->currentIndex();
    parent->addObserver(observer);
    observer->createXMLElement(parent->getXMLObservers());
    static_cast<ElementTreeModel*>(elementView->model())->createObserverItem(observer,index);
    updateReferences(parent);
    elementView->selectionModel()->setCurrentIndex(observer->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openElementEditor(false);
  }

  void MainWindow::addParameter(Parameter *parameter, EmbedItemData *parent) {
    updateUndos();
    QModelIndex index = parameterView->selectionModel()->currentIndex();
    auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
    parent->addParameter(parameter);
    parameter->createXMLElement(parent->createParameterXMLElement());
    updateParameterReferences(parent);
    model->createParameterItem(parameter,index);
    parameterView->selectionModel()->setCurrentIndex(parameter->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    openParameterEditor(false);
  }

  void MainWindow::pasteParameter(EmbedItemData *parent, Parameter *param) {
    updateUndos();
    DOMElement *parentele = parent->createParameterXMLElement();
    DOMElement *pele = static_cast<DOMElement*>(parentele->getOwnerDocument()->importNode(param->getXMLElement(),true));
    if(parameterBuffer.second) {
      auto *parent = param->getParent();
      parameterBuffer.first = nullptr;
      DOMNode *ps = param->getXMLElement()->getPreviousSibling();
      if(ps and X()%ps->getNodeName()=="#text")
        param->getXMLElement()->getParentNode()->removeChild(ps);
      param->getXMLElement()->getParentNode()->removeChild(param->getXMLElement());
      auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
      QModelIndex index = model->findItem(param,project->getParameterEmbedItem()->getModelIndex());
      if(index.isValid()) model->removeRow(index.row(), index.parent());
      parent->removeParameter(param);
      parent->maybeRemoveEmbedXMLElement();
    }
    Parameter *parameter=ObjectFactory::getInstance().create<Parameter>(pele);
    parentele->insertBefore(pele,nullptr);
    parameter->setXMLElement(pele);
    parameter->updateValue(true);
    parent->addParameter(parameter);
    parent->updateName();
    static_cast<ParameterTreeModel*>(parameterView->model())->createParameterItem(parameter,parent->getParameterEmbedItem()->getParameters()->getModelIndex());
    updateParameterReferences(parent);
    parameterView->selectionModel()->setCurrentIndex(parameter->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::loadParameter(EmbedItemData *parent) {
    LoadParameterDialog dialog;
    int result = dialog.exec();
    if(result) {
      updateUndos();
      if(parent->getNumberOfParameters()) removeParameter(parent);
      shared_ptr<DOMDocument> doc;
      QString file = dialog.getParameterFileName().isEmpty()?"":getProjectDir().absoluteFilePath(dialog.getParameterFileName());
      if(QFileInfo::exists(file)) {
	if(file.startsWith("//"))
	  file.replace('/','\\'); // xerces-c is not able to parse files from network shares that begin with "//"
	auto *parentele = parent->createEmbedXMLElement();
	if(dialog.referenceParameter()) {
          auto oldParameter = E(parentele)->getFirstElementChildNamed(PV%"Parameter");
          if(oldParameter)
            parentele->removeChild(oldParameter)->release();
          auto docFilename = D(parentele->getOwnerDocument())->getDocumentFilename();
          boost::filesystem::canonical(docFilename);
	  QDir parentDir = QDir(docFilename.parent_path().string().c_str());
	  E(parentele)->setAttribute("parameterHref",(dialog.getAbsoluteFilePath()?parentDir.absoluteFilePath(file):parentDir.relativeFilePath(file)).toStdString());
	  parent->setParameterFileItem(addFile(file));
	}
	else {
	  doc = mbxmlparserNoVal->parse(file.toStdString());
          if(!doc)
            statusBar()->showMessage("Unable to load or parse XML file: "+file);
          else {
            auto oldParameter = E(parentele)->getFirstElementChildNamed(PV%"Parameter");
            if(oldParameter)
              parentele->removeChild(oldParameter)->release();
	    parentele->insertBefore(static_cast<DOMElement*>(parentele->getOwnerDocument()->importNode(doc->getDocumentElement(),true)),parentele->getFirstElementChild());
          }
	}
      }
      parent->createParameters();
      parent->updateName();
      for(int i=0; i<parent->getNumberOfParameters(); i++)
	static_cast<ParameterTreeModel*>(parameterView->model())->createParameterItem(parent->getParameter(i),parent->getParameterEmbedItem()->getParameters()->getModelIndex());
      parameterView->scrollToBottom();
      updateParameterReferences(parent);
      parameterView->selectionModel()->setCurrentIndex(parent->getParameterEmbedItem()->getParameters()->getModelIndex(), QItemSelectionModel::ClearAndSelect);
      if(getAutoRefresh()) refresh();
    }
  }

  void MainWindow::removeParameter(EmbedItemData *parent) {
    updateUndos();
    auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
    QModelIndex index = parameterView->selectionModel()->currentIndex();
    int n = parent->getNumberOfParameters();
    if(parent->getParameterFileItem()) {
      for(int i=n-1; i>=0; i--)
        parent->removeParameter(parent->getParameter(i));
      parent->getEmbedXMLElement()->removeAttribute(u"parameterHref");
      parent->setParameterFileItem(nullptr);
    }
    else {
      for(int i=n-1; i>=0; i--) {
        auto *parameter = parent->getParameter(i);
        parameterBuffer.first = nullptr;
        DOMNode *ps = parameter->getXMLElement()->getPreviousSibling();
        if(ps and X()%ps->getNodeName()=="#text")
          parameter->getXMLElement()->getParentNode()->removeChild(ps);
        parameter->getXMLElement()->getParentNode()->removeChild(parameter->getXMLElement());
        parent->removeParameter(parameter);
      }
    }
    parent->maybeRemoveEmbedXMLElement();
    updateParameterReferences(parent);
    model->removeRows(0,n,index);
    if(getAutoRefresh()) refresh();
  }

  DOMElement* MainWindow::pasteElement(Element *parent, Element *element) {
    updateUndos();
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    DOMElement *ele = static_cast<DOMElement*>(parent->getXMLElement()->getOwnerDocument()->importNode(element->getEmbedXMLElement()?element->getEmbedXMLElement():element->getXMLElement(),true));
    if(elementBuffer.second) {
      elementBuffer.first = nullptr;
      auto *parent = element->getParent();
      QModelIndex index = model->findItem(element,project->getDynamicSystemSolver()->getModelIndex());
      model->removeRow(index.row(), index.parent());
      element->removeXMLElement();
      parent->removeElement(element);
      updateParameterTreeAll();
    }
    return ele;
  }

  DOMElement* MainWindow::loadEmbedItemData(EmbedItemData *parent, const QString &title) {
    DOMElement *element = nullptr;
    LoadModelDialog dialog(title);
    int result = dialog.exec();
    if(result) {
      updateUndos();
      shared_ptr<DOMDocument> doc;
      QString file = dialog.getParameterFileName().isEmpty()?"":getProjectDir().absoluteFilePath(dialog.getParameterFileName());
      if(QFileInfo::exists(file)) {
	if(file.startsWith("//"))
	  file.replace('/','\\'); // xerces-c is not able to parse files from network shares that begin with "//"
	element = D(parent->getXMLElement()->getOwnerDocument())->createElement(PV%"Embed");
	if(dialog.referenceParameter()) {
          auto docFilename = D(parent->getXMLElement()->getOwnerDocument())->getDocumentFilename();
          boost::filesystem::canonical(docFilename);
	  QDir parentDir = QDir(docFilename.parent_path().string().c_str());
	  E(element)->setAttribute("parameterHref",(dialog.getAbsoluteParameterFilePath()?parentDir.absoluteFilePath(file):parentDir.relativeFilePath(file)).toStdString());
	}
	else {
	  doc = mbxmlparserNoVal->parse(file.toStdString());
          if(!doc)
            statusBar()->showMessage("Unable to load or parse XML file: "+file);
          else {
	    DOMElement *ele = static_cast<DOMElement*>(parent->getXMLElement()->getOwnerDocument()->importNode(doc->getDocumentElement(),true));
	    element->insertBefore(ele,nullptr);
          }
	}
      }
      file = dialog.getModelFileName().isEmpty()?"":getProjectDir().absoluteFilePath(dialog.getModelFileName());
      if(QFileInfo::exists(file)) {
	if(file.startsWith("//"))
	  file.replace('/','\\'); // xerces-c is not able to parse files from network shares that begin with "//"
	if(dialog.referenceModel()) {
	  if(not element) element = D(parent->getXMLElement()->getOwnerDocument())->createElement(PV%"Embed");
          auto docFilename = D(parent->getXMLElement()->getOwnerDocument())->getDocumentFilename();
          boost::filesystem::canonical(docFilename);
	  QDir parentDir = QDir(docFilename.parent_path().string().c_str());
	  E(element)->setAttribute("href",(dialog.getAbsoluteModelFilePath()?parentDir.absoluteFilePath(file):parentDir.relativeFilePath(file)).toStdString());
	}
	else {
	  doc = mbxmlparserNoVal->parse(file.toStdString());
          if(!doc)
            statusBar()->showMessage("Unable to load or parse XML file: "+file);
          else {
	    DOMElement *ele = static_cast<DOMElement*>(parent->getXMLElement()->getOwnerDocument()->importNode(doc->getDocumentElement(),true));
	    if(element) element->insertBefore(ele,nullptr);
	    else element = ele;
          }
	}
      }
    }
    return element;
  }

  template<class Container>
  QModelIndex MainWindow::getContainerIndex(Element *parent) {
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    for(int row=0; row<model->rowCount(parent->getModelIndex()); row++) {
      auto containerIndex = model->index(row, 0, parent->getModelIndex());
      auto *container = model->getItem(containerIndex)->getItemData();
      if(dynamic_cast<Container*>(container)) return containerIndex;
    }
    return QModelIndex();
  }

  bool MainWindow::createFrame(DOMElement *ele, Element *parent, bool showDialogOnError) {
    if(not ele) return false;
    Frame *frame = Embed<FixedRelativeFrame>::create(ele,parent);
    if(not frame)
      frame = Embed<NodeFrame>::create(ele,parent);
    if(not frame) {
      if(showDialogOnError) QMessageBox::warning(this, "Create frame", "Cannot create frame.");
      return false;
    }
    parent->getXMLFrames()->insertBefore(ele, nullptr);
    parent->addFrame(frame);
    frame->create();
    updateReferences(parent);
    static_cast<ElementTreeModel*>(elementView->model())->createFrameItem(frame,getContainerIndex<FrameItemData>(parent));
    elementView->selectionModel()->setCurrentIndex(frame->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
    return true;
  }

  bool MainWindow::createContour(DOMElement *ele, Element *parent, bool showDialogOnError) {
    if(not ele) return false;
    Contour *contour = Embed<Contour>::create(ele,parent);
    if(not contour) {
      if(showDialogOnError) QMessageBox::warning(this, "Create contour", "Cannot create contour.");
      return false;
    }
    parent->getXMLContours()->insertBefore(ele, nullptr);
    parent->addContour(contour);
    contour->create();
    updateReferences(parent);
    static_cast<ElementTreeModel*>(elementView->model())->createContourItem(contour,getContainerIndex<ContourItemData>(parent));
    elementView->selectionModel()->setCurrentIndex(contour->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
    return true;
  }

  bool MainWindow::createGroup(DOMElement *ele, Element *parent, bool showDialogOnError) {
    if(not ele) return false;
    Group *group = Embed<Group>::create(ele,parent);
    if(not group) {
      if(showDialogOnError) QMessageBox::warning(this, "Create group", "Cannot create group.");
      return false;
    }
    parent->getXMLGroups()->insertBefore(ele, nullptr);
    parent->addGroup(group);
    group->create();
    updateReferences(parent);
    static_cast<ElementTreeModel*>(elementView->model())->createGroupItem(group,getContainerIndex<GroupItemData>(parent));
    elementView->selectionModel()->setCurrentIndex(group->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
    return true;
  }

  bool MainWindow::createObject(DOMElement *ele, Element *parent, bool showDialogOnError) {
    if(not ele) return false;
    Object *object = Embed<Object>::create(ele,parent);
    if(not object) {
      if(showDialogOnError) QMessageBox::warning(this, "Create object", "Cannot create object.");
      return false;
    }
    parent->getXMLObjects()->insertBefore(ele, nullptr);
    parent->addObject(object);
    object->create();
    updateReferences(parent);
    static_cast<ElementTreeModel*>(elementView->model())->createObjectItem(object,getContainerIndex<ObjectItemData>(parent));
    elementView->selectionModel()->setCurrentIndex(object->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
    return true;
  }

  bool MainWindow::createLink(DOMElement *ele, Element *parent, bool showDialogOnError) {
    if(not ele) return false;
    Link *link = Embed<Link>::create(ele,parent);
    if(not link) {
      if(showDialogOnError) QMessageBox::warning(this, "Create link", "Cannot create link.");
      return false;
    }
    parent->getXMLLinks()->insertBefore(ele, nullptr);
    parent->addLink(link);
    link->create();
    updateReferences(parent);
    static_cast<ElementTreeModel*>(elementView->model())->createLinkItem(link,getContainerIndex<LinkItemData>(parent));
    elementView->selectionModel()->setCurrentIndex(link->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
    return true;
  }

  bool MainWindow::createConstraint(DOMElement *ele, Element *parent, bool showDialogOnError) {
    if(not ele) return false;
    Constraint *constraint = Embed<Constraint>::create(ele,parent);
    if(not constraint) {
      if(showDialogOnError) QMessageBox::warning(this, "Create constraint", "Cannot create constraint.");
      return false;
    }
    parent->getXMLConstraints()->insertBefore(ele, nullptr);
    parent->addConstraint(constraint);
    constraint->create();
    updateReferences(parent);
    static_cast<ElementTreeModel*>(elementView->model())->createConstraintItem(constraint,getContainerIndex<ConstraintItemData>(parent));
    elementView->selectionModel()->setCurrentIndex(constraint->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
    return true;
  }

  bool MainWindow::createObserver(DOMElement *ele, Element *parent, bool showDialogOnError) {
    if(not ele) return false;
    Observer *observer = Embed<Observer>::create(ele,parent);
    if(not observer) {
      if(showDialogOnError) QMessageBox::warning(this, "Create observer", "Cannot create observer.");
      return false;
    }
    parent->getXMLObservers()->insertBefore(ele, nullptr);
    parent->addObserver(observer);
    observer->create();
    updateReferences(parent);
    static_cast<ElementTreeModel*>(elementView->model())->createObserverItem(observer,getContainerIndex<ObserverItemData>(parent));
    elementView->selectionModel()->setCurrentIndex(observer->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
    return true;
  }

  void MainWindow::createAny(xercesc::DOMElement *ele, Element *parent, const FQN &requestedXMLType) {
    if     (requestedXMLType==MBSIM%"Frame"     ) createFrame     (ele, parent);
    else if(requestedXMLType==MBSIM%"Contour"   ) createContour   (ele, parent);
    else if(requestedXMLType==MBSIM%"Group"     ) createGroup     (ele, parent);
    else if(requestedXMLType==MBSIM%"Object"    ) createObject    (ele, parent);
    else if(requestedXMLType==MBSIM%"Link"      ) createLink      (ele, parent);
    else if(requestedXMLType==MBSIM%"Constraint") createConstraint(ele, parent);
    else if(requestedXMLType==MBSIM%"Observer"  ) createObserver  (ele, parent);
    else
      QMessageBox::warning(this, "Create element", "Unknown container type of imported/referenced element.");
// NOTE: The below code does not work for element not known to the GUI (=Unknown<Container> type)
//       We can only make createAny to work by checking if the type of the XML "ele" is derived from the corresponding XML container type but this
//       is only possible then the GUI loads XML files with a validating parser (which is not yet done)
//    MBXMLUtils::FQN newXMLType;
//    if     (createFrame     (ele, parent, false)) { newXMLType=MBSIM%"Frame"; }
//    else if(createContour   (ele, parent, false)) { newXMLType=MBSIM%"Contour"; }
//    else if(createGroup     (ele, parent, false)) { newXMLType=MBSIM%"Group"; }
//    else if(createObject    (ele, parent, false)) { newXMLType=MBSIM%"Object"; }
//    else if(createLink      (ele, parent, false)) { newXMLType=MBSIM%"Link"; }
//    else if(createConstraint(ele, parent, false)) { newXMLType=MBSIM%"Constraint"; }
//    else if(createObserver  (ele, parent, false)) { newXMLType=MBSIM%"Observer"; }
//
//    if(newXMLType==MBXMLUtils::FQN())
//      QMessageBox::warning(this, "Create element", "Unknown container type of imported/referenced element.");
//
//    if(newXMLType != requestedXMLType)
//      QMessageBox::information(this, "Create element", ("The imported/referenced element is not of the selected container type '"+requestedXMLType.second+"'.\n"+
//                                                        "It's added to it's corresponding container type '"+newXMLType.second+"'.").c_str());
  }

  void MainWindow::createDynamicSystemSolver(DOMElement *ele) {
    if(not ele) return;
    auto pindex = project->getDynamicSystemSolver()->getParameterEmbedItem()->getModelIndex();
    static_cast<ParameterTreeModel*>(parameterView->model())->removeRow(pindex.row(), pindex.parent());
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    model->removeRows(0,model->rowCount(project->getModelIndex()),project->getModelIndex());
    project->getDynamicSystemSolver()->removeXMLElement(true);
    DynamicSystemSolver *dss = Embed<DynamicSystemSolver>::create(ele,project);
    if(not dss) {
      QMessageBox::warning(this, "Create dynamic system solver", "Cannot create dynamic system solver.");
      return;
    }
    project->getXMLElement()->insertBefore(ele, project->getSolver()->getEmbedXMLElement()?project->getSolver()->getEmbedXMLElement():project->getSolver()->getXMLElement());
    project->setDynamicSystemSolver(dss);
    dss->create();
    model->createGroupItem(dss,project->getModelIndex());
    model->createSolverItem(project->getSolver(),project->getModelIndex());
    elementView->selectionModel()->setCurrentIndex(dss->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
    if(getAutoRefresh()) refresh();
  }

  void MainWindow::createSolver(DOMElement *ele) {
    if(not ele) return;
    QModelIndex pindex = project->getSolver()->getParameterEmbedItem()->getModelIndex();
    static_cast<ParameterTreeModel*>(parameterView->model())->removeRow(pindex.row(), pindex.parent());
    auto *model = static_cast<ElementTreeModel*>(elementView->model());
    model->removeRow(project->getSolver()->getModelIndex().row(), project->getModelIndex());

    project->getSolver()->removeXMLElement(true);

    Solver *solver = Embed<Solver>::create(ele,project);
    if(not solver) {
      QMessageBox::warning(this, "Create solver", "Cannot create solver.");
      return;
    }
    project->getXMLElement()->insertBefore(ele, nullptr);
    project->setSolver(solver);
    solver->create();
    model->createSolverItem(solver,project->getModelIndex());
    elementView->selectionModel()->setCurrentIndex(solver->getModelIndex(), QItemSelectionModel::ClearAndSelect);
    updateParameterTreeAll();
  }

  void MainWindow::editElementSource() {
    if(not editorIsOpen()) {
      QModelIndex index = elementView->selectionModel()->currentIndex();
      auto *element = static_cast<EmbedItemData*>(static_cast<ElementTreeModel*>(elementView->model())->getItem(index)->getItemData());
      auto editor = new XMLPropertyDialog(element);
      if(dynamic_cast<Project*>(element)) {
        editor->setOk(false);
        editor->setApply(false);
      }
      editor->setAttribute(Qt::WA_DeleteOnClose);
      editor->toWidget();
      editor->show();
      connect(editor,&QDialog::finished,this,[=](){
        if(editor->result()==QDialog::Accepted) {
          updateUndos();
          editor->fromWidget();
          element->clear();
          auto *model = static_cast<ElementTreeModel*>(elementView->model());
          QModelIndex index = model->findItem(element,project->getModelIndex());
          model->removeRows(0,model->rowCount(index),index);
          element->create();
          model->updateElementItem(static_cast<Element*>(element));
          updateReferences(element);
          if(getAutoRefresh()) refresh();
        }
      });
      connect(editor,&ElementPropertyDialog::apply,this,[=](){
        updateUndos();
        editor->fromWidget();
        element->clear();
        auto *model = static_cast<ElementTreeModel*>(elementView->model());
	QModelIndex index = model->findItem(element,project->getModelIndex());
        model->removeRows(0,model->rowCount(index),index);
        element->create();
        model->updateElementItem(static_cast<Element*>(element));
        updateReferences(element);
        if(getAutoRefresh()) refresh();
      });
    }
  }

  void MainWindow::editParametersSource() {
    if(not editorIsOpen()) {
      QModelIndex index = parameterView->selectionModel()->currentIndex();
      auto *item = static_cast<Parameters*>(static_cast<ParameterTreeModel*>(parameterView->model())->getItem(index)->getItemData());
      EmbedItemData *parent = item->getParent();
      auto editor = new ParameterXMLPropertyDialog(parent);
      editor->setAttribute(Qt::WA_DeleteOnClose);
      editor->toWidget();
      editor->show();
      connect(editor,&QDialog::finished,this,[=](){
        if(editor->result()==QDialog::Accepted) {
          updateUndos();
          editor->fromWidget();
          int n = parent->getNumberOfParameters();
          for(int i=n-1; i>=0; i--) parent->removeParameter(parent->getParameter(i));
          QModelIndex index = parent->getParameterEmbedItem()->getParameters()->getModelIndex();
          auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
          model->removeRows(0,n,index);
          parent->createParameters();
          model->updateParameterItem(parent->getParameterEmbedItem());
          updateParameterReferences(parent);
          if(getAutoRefresh()) refresh();
          updateParameterTreeAll();
        }
      });
      connect(editor,&ElementPropertyDialog::apply,this,[=](){
        updateUndos();
        editor->fromWidget();
        int n = parent->getNumberOfParameters();
        for(int i=n-1; i>=0; i--) parent->removeParameter(parent->getParameter(i));
        QModelIndex index = parent->getParameterEmbedItem()->getParameters()->getModelIndex();
        auto *model = static_cast<ParameterTreeModel*>(parameterView->model());
        model->removeRows(0,n,index);
        parent->createParameters();
        model->updateParameterItem(parent->getParameterEmbedItem());
        updateParameterReferences(parent);
        if(getAutoRefresh()) refresh();
        updateParameterTreeAll();
      });
    }
  }

  void MainWindow::dragEnterEvent(QDragEnterEvent *event) {
    if (event->mimeData()->hasUrls()) {
      event->acceptProposedAction();
    }
  }

  void MainWindow::dropEvent(QDropEvent *event) {
    for (int i = 0; i < event->mimeData()->urls().size(); i++) {
      QString path = event->mimeData()->urls()[i].toLocalFile().toLocal8Bit().data();
      if(path.endsWith(".mbsx")) {
	if(path.startsWith("//"))
	  path.replace('/','\\'); // xerces-c is not able to parse files from network shares that begin with "//"
	loadProject(path);
      }
    }
  }

  void MainWindow::closeEvent(QCloseEvent *event) {
    QSettings settings;
    // auto refresh is deactivated as a refresh is not allowed when the main window is closed
    // so we store the state of auto refresh here and restore it later
    auto checked = settings.value("mainwindow/options/autorefresh", true).toBool();
    settings.setValue("mainwindow/options/autorefresh", false);
    if(maybeSave()) {
      settings.setValue("mainwindow/geometry", saveGeometry());
      settings.setValue("mainwindow/state", saveState());
      settings.setValue("mainwindow/elementview/header/state", elementView->header()->saveState());
      settings.setValue("mainwindow/parameterview/header/state", parameterView->header()->saveState());
      event->accept();
    }
    else
      event->ignore();
    // restore the state of auto refresh
    settings.setValue("mainwindow/options/autorefresh", checked);
  }

  void MainWindow::showEvent(QShowEvent *event) {
    QSettings settings;
    restoreGeometry(settings.value("mainwindow/geometry").toByteArray());
    restoreState(settings.value("mainwindow/state").toByteArray());
    elementView->header()->restoreState(settings.value("mainwindow/elementview/header/state").toByteArray());
    parameterView->header()->restoreState(settings.value("mainwindow/parameterview/header/state").toByteArray());
    static bool firstCall = true;
    if(autoExit && firstCall) {
      firstCall = false;
      setWindowState(Qt::WindowMinimized);
    }
    QMainWindow::showEvent(event);
  }

  void MainWindow::openRecentProjectFile() {
    if(maybeSave()) {
      auto *action = qobject_cast<QAction *>(sender());
      if (action)
        loadProject(action->data().toString());
    }
  }

  void MainWindow::setCurrentProjectFile(const QString &fileName) {

    QSettings settings;
    QStringList files = settings.value("mainwindow/recentProjectFileList").toStringList();
    files.removeAll(fileName);
    files.prepend(fileName);
    while(files.size() > maxRecentFiles)
      files.removeLast();

    settings.setValue("mainwindow/recentProjectFileList", files);

    for(auto widget : QApplication::topLevelWidgets()) {
      auto *mainWin = dynamic_cast<MainWindow*>(widget);
      if(mainWin)
        mainWin->updateRecentProjectFileActions();
    }
  }

  void MainWindow::updateRecentProjectFileActions() {
    QSettings settings;
    QStringList files = settings.value("mainwindow/recentProjectFileList").toStringList();

    int numRecentFiles = qMin(files.size(), (int)maxRecentFiles);

    for (int i = 0; i < numRecentFiles; ++i) {
      QString text = QDir::current().relativeFilePath(files[i]);
      recentProjectFileActs[i]->setText(text);
      recentProjectFileActs[i]->setData(files[i]);
      recentProjectFileActs[i]->setVisible(true);
    }
    for (int j = numRecentFiles; j < maxRecentFiles; ++j)
      recentProjectFileActs[j]->setVisible(false);

    //separatorAct->setVisible(numRecentFiles > 0);
  }

  void MainWindow::stop() {
    echoView->addOutputText("<span class=\"MBSIMGUI_ERROR\">'Stop simulation' clicked</span>\n");
    echoView->updateOutput(true);
    processSimulate.terminate();
  }

  void MainWindow::terminate() {
    echoView->addOutputText("<span class=\"MBSIMGUI_ERROR\">'Terminate background tasks' clicked</span>\n");
    echoView->updateOutput(true);
    for(auto *process : {&processSimulate, &processRefresh, &processCreateFMU})
      if(process->state()!=QProcess::NotRunning)
        process->terminate();
  }

  void MainWindow::kill() {
    echoView->addOutputText("<span class=\"MBSIMGUI_ERROR\">'Kill background tasks' clicked</span>\n");
    echoView->updateOutput(true);
    for(auto *process : {&processSimulate, &processRefresh, &processCreateFMU})
      if(process->state()!=QProcess::NotRunning)
        process->kill();
  }

  void MainWindow::flexibleBodyTool() {
    if(not fbt)
      fbt = new FlexibleBodyTool(this);
    fbt->show();
  }

  boost::filesystem::path MainWindow::getInstallPath() {
    static boost::filesystem::path installPath(boost::dll::program_location().parent_path().parent_path());
    return installPath;
  }

  void MainWindow::createFMU() {
    QString fmuFileName;
    if(projectFile.endsWith(QString::fromStdString(NO_FILENAME)))
      fmuFileName = "MBS.fmu";
    else
      fmuFileName = QFileInfo(projectFile).baseName()+".fmu";
    CreateFMUDialog dialog(getProjectDir().absoluteFilePath(fmuFileName));
    int result = dialog.exec();
    if(result) {
      if(not dialog.getFileName().isEmpty()) {
	QMessageBox::StandardButton ret = QMessageBox::Yes;
	if(QFileInfo::exists(dialog.getFileName()))
	  ret = QMessageBox::question(this, "Replace file", "A file named " + dialog.getFileName() + " already exists. Do you want to replace it?", QMessageBox::Yes | QMessageBox::No);
	if(ret == QMessageBox::Yes) {
	  shared_ptr<DOMDocument> doc=mbxmlparser->createDocument();
	  doc->setDocumentURI(X()%D(this->doc)->getDocumentFilename().string());
	  auto *newDocElement = static_cast<DOMElement*>(doc->importNode(this->doc->getDocumentElement(), true));
	  doc->insertBefore(newDocElement, nullptr);
	  project->processIDAndHref(newDocElement);
	  QString uniqueTempDir_ = QString::fromStdString(uniqueTempDir.string());
	  QString projectFile = uniqueTempDir_+"/MBS_tmp.mbsx";
          DOMParser::serialize(doc.get(), projectFile.toStdString(), true);
	  QStringList arg;
	  if(dialog.cosim()) arg.append("--cosim");
	  if(not dialog.compression()) arg.append("--nocompress");
	  if(not dialog.parameters()) arg.append("--noparam");
	  auto modulePath = dialog.getModulePath();
          if(not modulePath.isEmpty()) {
            arg.append("--modulePath");
            arg.append(modulePath);
          }
	  arg.append(projectFile);
	  clearEchoView("Running 'createFMU' to create a FMU from the model:\n\n");
          echoView->updateOutput(true);
	  processCreateFMU.setWorkingDirectory(uniqueTempDir_);
	  fmuFileName = dialog.getFileName();
	  processCreateFMU.start(QString::fromStdString((getInstallPath()/"bin"/"mbsimCreateFMU").string()), arg);
          connect(&processCreateFMU, &QProcess::readyReadStandardOutput, this, [=]() {
            if(processCreateFMU.isOpen()) {
              auto output=processCreateFMU.readAllStandardOutput();
              if(!output.isEmpty())
                updateEchoView(output);
            }
          });
          connect(&processCreateFMU, &QProcess::readyReadStandardError, this, [=]() {
            if(processCreateFMU.isOpen()) {
              auto output=processCreateFMU.readAllStandardOutput();
              if(!output.isEmpty())
                updateStatusMessage(output);
            }
          });
	  connect(&processCreateFMU, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),this,[=]() {
	    if(QFile::exists(fmuFileName))
	      QFile::remove(fmuFileName);
	    QFile::copy((uniqueTempDir/"mbsim.fmu").string().c_str(),fmuFileName);
	  });
	  statusBar()->showMessage(tr("Create FMU"));
	}
      }
    }
  }

  void MainWindow::updateEchoViewSlot(const QByteArray &data) {
    echoView->addOutputText(data.constData());

    static qint64 last=0;
    static QTimer singleShot;
    static int delta=100;
    if(last==0) {
      singleShot.setSingleShot(true);
      singleShot.callOnTimeout([this](){
        auto cur=QDateTime::currentMSecsSinceEpoch();
        echoView->updateOutput(true);
        last=QDateTime::currentMSecsSinceEpoch();
        delta = std::max(100ll, std::min(500ll, last-cur));
      });
    }

    auto cur=QDateTime::currentMSecsSinceEpoch();
    if(cur>last+delta) {
      singleShot.stop();
      echoView->updateOutput(true);
      last=QDateTime::currentMSecsSinceEpoch();
      delta = std::max(100ll, std::min(500ll, last-cur));
    }
    else if(!singleShot.isActive())
      singleShot.start(last+delta-cur);
  }

  void MainWindow::clearEchoView(const QString &initialText) {
    echoView->clearOutput();
    echoView->addOutputText(initialText);
  }

  void MainWindow::updateStatusMessageSlot(const QByteArray &data) {
    static string ss;
    ss+=data.constData();

    // remove multiple newline at and of ss
    int i=ss.length()-1;
    for(; i>=1; --i)
      if(ss[i]!='\n' || ss[i-1]!='\n')
        break;
    ss=ss.substr(0,i+1);

    auto out=[this](){
      // show only last line one empty line
      if(ss.empty())
        return;
      auto end = ss[ss.length()-1]=='\n' ? ss.length()-1 : ss.rfind('\n');
      if(end==string::npos)
        return;
      auto start = ss.rfind('\n', end-1);
      if(start==string::npos)
        start=0;
      statusBar()->showMessage(QString::fromStdString(ss.substr(start, end-start)));
      ss=ss.substr(end+1);
    };

    static qint64 last=0;
    static QTimer singleShot;
    if(last==0) {
      singleShot.setSingleShot(true);
      singleShot.callOnTimeout([out](){
        out();
        last=QDateTime::currentMSecsSinceEpoch();
      });
    }

    const int delta=250;
    auto cur=QDateTime::currentMSecsSinceEpoch();
    if(cur>last+delta) {
      singleShot.stop();
      out();
      last=QDateTime::currentMSecsSinceEpoch();
    }
    else if(!singleShot.isActive())
      singleShot.start(last+delta-cur);
  }

  void MainWindow::openMBVObjectDoubleClicked(std::string name, OpenMBVGUI::Object* obj) {
    if(!elementView->currentIndex().isValid())
      selectElement(name, obj);
    openElementEditor();
  }

  void MainWindow::openElementEditor(bool config) {
    if(not editorIsOpen()) {
      QModelIndex index = elementView->selectionModel()->currentIndex();
      auto *element = dynamic_cast<EmbedItemData*>(static_cast<ElementTreeModel*>(elementView->model())->getItem(index)->getItemData());
      if(element) {
        auto editor = element->createPropertyDialog();
        editor->setAttribute(Qt::WA_DeleteOnClose);
        if(config)
          editor->toWidget();
        else
          editor->setCancel(false);
        editor->show();
        connect(editor,&QDialog::finished,this,[=](){
          if(editor->result()==QDialog::Accepted) {
	    if(editor->getCancel())
              updateUndos();
            editor->fromWidget();
	    updateNames(element);
            if(getAutoRefresh()) refresh();
          }
        });
        connect(editor,&ElementPropertyDialog::apply,this,[=](){
          if(editor->getCancel())
            updateUndos();
          editor->fromWidget();
	  updateNames(element);
          if(getAutoRefresh()) refresh();
          editor->setCancel(true);
        });
        connect(editor,&ElementPropertyDialog::showXMLHelp,[element](){
          // generate url for current element
          string url="file://"+(getInstallPath()/"share"/"mbxmlutils"/"doc").string();
          string ns=element->getXMLType().first;
          replace(ns.begin(), ns.end(), ':', '_');
          replace(ns.begin(), ns.end(), '.', '_');
          replace(ns.begin(), ns.end(), '/', '_');
          url+="/"+ns+"/index.html#"+element->getXMLType().second;
          QDesktopServices::openUrl(QUrl(url.c_str()));
        });
      }
    }
  }

  void MainWindow::openParameterEditor(bool config) {
    if(not editorIsOpen()) {
      QModelIndex index = parameterView->selectionModel()->currentIndex();
      auto *parameter = dynamic_cast<Parameter*>(static_cast<ParameterTreeModel*>(parameterView->model())->getItem(index)->getItemData());
      if(parameter) {
        auto editor = parameter->createPropertyDialog();
        editor->setAttribute(Qt::WA_DeleteOnClose);
        if(config)
          editor->toWidget();
        else
          editor->setCancel(false);
        editor->show();
        connect(editor,&QDialog::finished,this,[=](){
          if(editor->result()==QDialog::Accepted) {
	    if(editor->getCancel())
              updateUndos();
            editor->fromWidget();
	    updateValues(parameter->getParent());
            MainWindow::updateNameOfCorrespondingElementAndItsChilds(parameter->getParent()->getModelIndex());
            elementViewFilter->updateItem(parameter->getParent()->getModelIndex(),true);
            if(getAutoRefresh()) refresh();
            updateParameterTreeAll();
          }
        });
        connect(editor,&ParameterPropertyDialog::apply,this,[=](){
          if(editor->getCancel())
            updateUndos();
          editor->fromWidget();
	  updateValues(parameter->getParent());
          MainWindow::updateNameOfCorrespondingElementAndItsChilds(parameter->getParent()->getModelIndex());
          elementViewFilter->updateItem(parameter->getParent()->getModelIndex(),true);
          if(getAutoRefresh()) refresh();
          updateParameterTreeAll();
          editor->setCancel(true);
        });
        connect(editor,&ElementPropertyDialog::showXMLHelp,[](){
          QDesktopServices::openUrl(QUrl(("file://"+getInstallPath().string()+"/share/mbxmlutils/doc/http___www_mbsim-env_de_MBXMLUtils/index.html#parameters").c_str()));
        });
      }
    }
  }

  void MainWindow::openCloneEditor() {
    if(not editorIsOpen()) {
      QModelIndex index = elementView->selectionModel()->currentIndex();
      auto *element = dynamic_cast<Element*>(static_cast<ElementTreeModel*>(elementView->model())->getItem(index)->getItemData());
      if(element) {
        auto editor = new ClonePropertyDialog(element);
        editor->setAttribute(Qt::WA_DeleteOnClose);
        editor->toWidget();
        editor->show();
        connect(editor,&QDialog::finished,this,[=](){
          if(editor->result()==QDialog::Accepted) {
	    if(editor->getCancel())
              updateUndos();
            editor->fromWidget();
            elementViewFilter->updateItem(index,true);
            if(getAutoRefresh()) refresh();
          }
        });
        connect(editor,&ElementPropertyDialog::apply,this,[=](){
          if(editor->getCancel())
            updateUndos();
          editor->fromWidget();
          elementViewFilter->updateItem(index,true);
          if(getAutoRefresh()) refresh();
        });
      }
    }
  }

  FileItemData* MainWindow::addFile(const QFileInfo &fileName) {
    for(size_t i=0; i<file.size(); i++) {
      if(fileName==file[i]->getFileInfo())
        return file[i];
    }
    auto doc = mw->mbxmlparserNoVal->parse(fileName.absoluteFilePath().toStdString());
    if(!doc)
      throw runtime_error("Unable to load or parse XML file: "+fileName.absoluteFilePath().toStdString());
    auto *fileItem = new FileItemData(doc);
    file.push_back(fileItem);
    static_cast<FileTreeModel*>(fileView->model())->createFileItem(fileItem);
    return fileItem;
  }

  void MainWindow::removeFile(FileItemData *fileItem) {
    auto *model = static_cast<FileTreeModel*>(fileView->model());
    QModelIndex index = model->findItem(fileItem,QModelIndex());
    fileView->model()->removeRow(index.row(),QModelIndex());
    for(auto it = file.begin(); it != file.end(); ++it) {
      if(*it==fileItem) {
        file.erase(it);
        break;
      }
    }
    delete fileItem;
  }

  void MainWindow::convertDocument() {
    QString file=QFileDialog::getOpenFileName(this, "Open MBSim file", getProjectPath(), "MBSim files (*.mbsx);;MBSim model files (*.mbsmx);;XML files (*.xml);;All files (*.*)");
    if(not(file.isEmpty())) {
      auto doc = mbxmlparserNoVal->parse(file.toStdString());
      if(!doc) {
        statusBar()->showMessage("Unable to load or parse XML file: "+file);
        return;
      }
      DOMNodeList* list = doc->getElementsByTagName(u"naturalModeScaleFactor");
      for(size_t j=0; j<list->getLength(); j++)
	doc->renameNode(list->item(j),X()%MBSIMCONTROL.getNamespaceURI(),u"normalModeScaleFactor");
      list = doc->getElementsByTagName(u"naturalModeScale");
      for(size_t j=0; j<list->getLength(); j++)
	doc->renameNode(list->item(j),X()%MBSIMCONTROL.getNamespaceURI(),u"normalModeScale");
      list = doc->getElementsByTagName(u"visualizeNaturalModeShapes");
      for(size_t j=0; j<list->getLength(); j++)
	doc->renameNode(list->item(j),X()%MBSIMCONTROL.getNamespaceURI(),u"visualizeNormalModes");
      list = doc->getElementsByTagName(u"SymbolicFunction");
      for(size_t j=0; j<list->getLength(); j++) {
	if(not E(static_cast<DOMElement*>(list->item(j)))->getFirstElementChildNamed(MBSIM%"definition")) {
	  auto *node = doc->renameNode(list->item(j),X()%MBSIM.getNamespaceURI(),u"definition");
	  DOMElement *ele = D(doc)->createElement(MBSIM%"SymbolicFunction");
	  node->getParentNode()->insertBefore(ele,node);
	  ele->insertBefore(node,nullptr);
	}
      }
      file=QFileDialog::getSaveFileName(this, "Save MBSim file", file, "MBSim files (*.mbsx);;MBSim model files (*.mbsmx);;XML files (*.xml);;All files (*.*)");
      if(not(file.isEmpty())) {
	try {
          DOMParser::serialize(doc.get(), file.toStdString(), true);
	}
	catch(const std::exception &ex) {
          mw->setErrorOccured();
          mw->statusBar()->showMessage(ex.what());
	  cerr << ex.what() << endl;
	}
	catch(...) {
          mw->setErrorOccured();
          mw->statusBar()->showMessage("Unknown exception");
	  cerr << "Unknown exception" << endl;
	}
      }
    }
  }

  void MainWindow::expandToDepth(int depth) {
    if(elementView->hasFocus())
      elementView->expandToDepth(elementView->selectionModel()->currentIndex(),depth);
    else if(parameterView->hasFocus())
      parameterView->expandToDepth(parameterView->selectionModel()->currentIndex(),depth);
  }

  void MainWindow::setProcessActionsEnabled(bool enabled) {
    actionSimulate->setEnabled(enabled);
    actionCreateFMU->setEnabled(enabled);
    actionStateTable->setEnabled(enabled);
  }

  void MainWindow::setSimulateActionsEnabled(bool enabled) {
    actionOpenMBV->setEnabled(enabled);
    actionH5plotserie->setEnabled(enabled);
    actionSaveDataAs->setEnabled(enabled);
    actionSaveMBSimH5DataAs->setEnabled(enabled);
    actionSaveOpenMBVDataAs->setEnabled(enabled);
    actionSaveStateTableAs->setEnabled(enabled);
    if(enabled) {
      QSettings settings;
      bool saveFinalStateVector = settings.value("mainwindow/options/savestatevector", false).toBool();
      if(saveFinalStateVector)
        actionSaveStateVectorAs->setEnabled(true);
      if(dynamic_cast<LinearSystemAnalyzer*>(project->getSolver())) {
        actionSaveLinearSystemAnalysisAs->setEnabled(true);
        actionLinearSystemAnalysis->setEnabled(true);
      }
    }
    else {
      actionSaveStateVectorAs->setEnabled(false);
      actionSaveLinearSystemAnalysisAs->setEnabled(false);
      actionLinearSystemAnalysis->setEnabled(false);
    }
  }

  void MainWindow::prepareForPropertyDialogOpen() {
    openedEditors++;
    if(openedEditors>1)
      return;

    menuBar()->setEnabled(false);
    // some more actions a missing here???
    // - disable the toolbars, except the toolbar for openmbv
    // - disable context menus for elements
    // - ...
  }

  void MainWindow::prepareForPropertyDialogClose() {
    openedEditors--;
    if(openedEditors>0)
      return;

    menuBar()->setEnabled(true);
  }

  void MainWindow::updateNameOfCorrespondingElementAndItsChilds(const QModelIndex &index) {
    bool oldErrorOccured = mw->errorOccured;
    mw->errorOccured = false;
    auto model=static_cast<const ElementTreeModel*>(index.model());
    auto *item = model->getItem(index)->getItemData();
    if(auto *embedItemData = dynamic_cast<EmbedItemData*>(item); embedItemData && embedItemData->getXMLElement()) {
      embedItemData->updateName();
      for(int i=0; i<embedItemData->getNumberOfParameters(); ++i)
        embedItemData->getParameter(i)->updateValue(true);
    }
    QModelIndex childIndex;
    for(int i=0; (childIndex=model->index(i,0,index)).isValid(); ++i)
      updateNameOfCorrespondingElementAndItsChilds(childIndex);
    mw->errorOccured = mw->errorOccured || oldErrorOccured;
  }

  void MainWindow::setSceneViewOutdated(bool outdated) {
    auto switchNode = static_cast<SoSwitch*>(SoNode::getByName("mbsimgui_outdated_switch"));
    if(switchNode) {
      switchNode->whichChild.setValue(outdated ? -3 : -1);
      inlineOpenMBVMW->updateScene();
    }
  }

  bool MainWindow::getAutoRefresh() const {
    QSettings settings;
    return settings.value("mainwindow/options/autorefresh", true).toBool();
  }

  void MainWindow::setParameterValue(Parameter *parameter, const std::string &code) {
    // update undos
    updateUndos();
    // delete all XML child elements
    while(auto c = parameter->getXMLElement()->getFirstElementChild())
      parameter->getXMLElement()->removeChild(c)->release();
    // set new value as the first XML text child and using parameter.setValue
    auto text = E(parameter->getXMLElement())->getFirstTextChild();
    if(!text) { // if not text child exists -> create one
      text = parameter->getXMLElement()->getOwnerDocument()->createTextNode(u"");
      parameter->getXMLElement()->insertBefore(text, nullptr);
    }
    text->setData(X()%code);
    // call the usual updates (but not refresh which must be called explicitly by the user in the evaluator code)
    updateValues(parameter->getParent());
    updateNameOfCorrespondingElementAndItsChilds(parameter->getParent()->getModelIndex());
    elementViewFilter->updateItem(parameter->getParent()->getModelIndex(),true);
    updateParameterTreeAll();
  }

  void MainWindow::garbageCollectOnIdle() {
    // if someone requested a garbage collect do it on the next idle state (but only once if several requests occured)
    // this is done to e.g. release resorces (files) in the evaluator which are not closed propably but are not longer needed
    static bool garbageCollect { false };
    if(garbageCollect)
      return;
    garbageCollect = true;
    QTimer::singleShot(0, [this]() { // delay it two times, since we really want this at the end (even after other singleShot(0, ...) idle timers)
      QTimer::singleShot(0, [this]() {
        garbageCollect = false;
        eval->garbageCollect();
      });
    });
  }

}

extern "C" {

  // MBSimGUI::BasicPropertyDialog is rebuild in scripting engines like Python.
  // For this we need some functions from MainWindows callable from C
  void mbsimgui_MainWindow_prepareForPropertyDialogOpen() noexcept {
    try {
      assert(MBSimGUI::mw);
      MBSimGUI::mw->prepareForPropertyDialogOpen();
    }
    catch(...) {
      cerr<<"Internal error: this should never happen: prepareForPropertyDialogOpen failed!"<<endl;
    }
  }

  // MBSimGUI::BasicPropertyDialog is rebuild in scripting engines like Python.
  // For this we need some functions from MainWindows callable from C
  void mbsimgui_MainWindow_prepareForPropertyDialogClose() noexcept {
    try {
      assert(MBSimGUI::mw);
      MBSimGUI::mw->prepareForPropertyDialogClose();
    }
    catch(...) {
      cerr<<"Internal error: this should never happen: prepareForPropertyDialogClosed failed!"<<endl;
    }
  }

  void mbsimgui_Element_setParameterValue(MBSimGUI::EmbedItemData *element, const char* parName, const char *code) noexcept {
    try {
      string parName_(parName);
      string code_(code);
      QTimer::singleShot(0, [element, parName_, code_](){
        try {
          element->setParameterValue(parName_, code_);
        }
        catch(...) {
          cerr<<"Internal error: this should never happen: Element::setParameterValue failed!"<<endl;
        }
      });
    }
    catch(...) {
      cerr<<"Internal error: this should never happen: Element::setParameterValue failed!"<<endl;
    }
  }

  void mbsimgui_Parameter_setValue(MBSimGUI::Parameter *parameter, const char *code) noexcept {
    try {
      string code_(code);
      QTimer::singleShot(0, [parameter, code_](){
        try {
          assert(MBSimGUI::mw);
          MBSimGUI::mw->setParameterValue(parameter, code_);
        }
        catch(...) {
          cerr<<"Internal error: this should never happen: Parameter::setValue failed!"<<endl;
        }
      });
    }
    catch(...) {
      cerr<<"Internal error: this should never happen: Parameter::setValue failed!"<<endl;
    }
  }

  void mbsimgui_MainWindow_refresh() noexcept {
    try {
      QTimer::singleShot(0, [](){
        try {
          assert(MBSimGUI::mw);
          MBSimGUI::mw->refresh();
        }
        catch(...) {
          cerr<<"Internal error: this should never happen: MainWindow::refresh() failed!"<<endl;
        }
      });
    }
    catch(...) {
      cerr<<"Internal error: this should never happen: MainWindow::refresh() failed!"<<endl;
    }
  }

  int mbsimgui_MainWindow_maybeSave() noexcept {
    try {
      assert(MBSimGUI::mw);
      return MBSimGUI::mw->maybeSave() ? 1 : 0;
    }
    catch(...) {
      cerr<<"Internal error: this should never happen: MainWindow::maybeSave() failed!"<<endl;
    }
    return 0;
  }

}
