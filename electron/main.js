const { app, BrowserWindow } = require('electron');
const path = require('path');
function createWindow(){const win=new BrowserWindow({width:1280,height:860,autoHideMenuBar:true});win.loadFile(path.join(__dirname,'..','app','index.html'));}
app.whenReady().then(createWindow);
app.on('window-all-closed',()=>app.quit());
