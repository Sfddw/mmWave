//----------- CCS Debug Server Script to Flashing tool over JTAG  -------------------------//

// Import the DSS packages into our namespace to save on typing
importPackage(Packages.com.ti.debug.engine.scripting);
importPackage(Packages.com.ti.ccstudio.scripting.environment);
importPackage(Packages.java.lang);
importPackage(Packages.java.io);
importPackage(Packages.java.io.file);



flashMetaImageOverJtag();
function flashMetaImageOverJtag() {
    var currentDir = new File("").getAbsoluteFile().getAbsolutePath();
    var scriptBaseDir = currentDir;

    //User Programmable Value
    var mssImage = currentDir + "\\..\\..\\prebuilt_binaries\\sbl_jtag_uniflash.release.out";
    var SBLToFlash = currentDir + "\\sbl_qspi.release.tiimage";
    var ImageToFlash = currentDir + "\\awr2944_ccsdebug.appimage";
    var fileoffset_SBL = 0x0;
    var fileoffset_App = 0xA0000;
    var size_SBL = 0x2CAA1;
    var size_App = 0x174A1;

    //Not user Programmable until the application .out image is modified
    var Retraminit = 0x0212004C;
    var opstatus = 0xC5010000;
    var offset = 0xC5010004;
    var filesize = 0xC5010008;
    var opstatusVal = 0;
    


    
    print("********************************************************");
    print("********* Flash MetaImage to AWR2944 over JTAG *********");
    print("********************************************************");
    // Create our scripting environment object - which is the main entry point into any script and
    // the factory for creating other Scriptable ervers and Sessions
    var script = ScriptingEnvironment.instance()

    // Create a log file in the current directory to log script execution
    script.traceBegin(currentDir + "MSS_MasterLog.xml", "DefaultStylesheet.xsl")

    // Set our TimeOut
    //script.setScriptTimeout(15000)

    // Log everything
    script.traceSetConsoleLevel(TraceLevel.INFO)
    script.traceSetFileLevel(TraceLevel.ALL)

    // Get the Debug Server and start a Debug Session
    debugServer = script.getServer("DebugServer.1")
    debugServer.setConfig(currentDir + "\\AWR2944.ccxml")
    mssDebugSession_DAP = debugServer.openSession("*", "CS_DAP_0")
    

    // Connect to target DAP
    mssDebugSession_DAP.target.connect();
    print("DAP connected");

    // Call GEL function
    mssDebugSession_DAP.expression.evaluate('GEL_LoadGel("C:/Users/RTB/tool/awr2944/JtagFlashing.gel")');  //Please provide the full path
    mssDebugSession_DAP.expression.evaluate("do_all_SOP4()");
    print("Executed DAP gel");

    mssDebugSession_R5 = debugServer.openSession("*", "Cortex_R5_0") 
    // Connect to target R5
    mssDebugSession_R5.target.connect();
    print("R5 connected");

    // reset CORE
    mssDebugSession_R5.target.reset();

    //Load the program
    mssDebugSession_R5.memory.loadProgram(mssImage);
    //retram init
    mssDebugSession_R5.memory.writeWord(0, Retraminit, 0x00000001);  //required to halt the program later on to load the image mid execution

    //SBL offset
    mssDebugSession_R5.memory.writeWord(0, offset, fileoffset_SBL);  //Change offset based on where you want to flash

    //SBL size
    mssDebugSession_R5.memory.writeWord(0, filesize, size_SBL);  //file size in bytes converted to hex value

    //opstatus set to 0
    mssDebugSession_R5.memory.writeWord(0, opstatus, 0x0); //required to unhalt the program after changes

    print("Connected and loaded dbg image to MSS core");

    //start Execution
    mssDebugSession_R5.target.disconnect();
    java.lang.Thread.sleep(8000);
    print("Program execution started");

    mssDebugSession_R5.target.connect();
    //wait for opstatus to be 1 to load the SBL image
    while(opstatusVal!=1){
    opstatusVal = mssDebugSession_R5.memory.readWord(0, opstatus);
    }
    if(opstatusVal ==1 ){
        mssDebugSession_R5.memory.loadRaw(0, 0x88000020, SBLToFlash, 32, false);  //loads the SBL image

        //set status for application
        mssDebugSession_R5.memory.writeWord(0, offset, fileoffset_App);  //Change offset based on where you want to flash

        //Application size
        mssDebugSession_R5.memory.writeWord(0, filesize, size_App);  //file size in bytes converted to hex value   
        
        mssDebugSession_R5.target.disconnect();
        java.lang.Thread.sleep(8000);
        opstatusVal=0;
    }
    mssDebugSession_R5.target.connect();
    //set opstatus back to 0
    mssDebugSession_R5.memory.writeWord(0, opstatus, 0x0); //required to unhalt the program after changes

    mssDebugSession_R5.target.disconnect();
    java.lang.Thread.sleep(8000);

    mssDebugSession_R5.target.connect();

    //wait for opstatus to be 1 to load the Applciation image image
    while(opstatusVal!=1){
        opstatusVal = mssDebugSession_R5.memory.readWord(0, opstatus);
    }
    if(opstatusVal ==1 ){

        mssDebugSession_R5.memory.loadRaw(0, 0x88000020, ImageToFlash, 32, false);  //loads the application image
        mssDebugSession_R5.target.disconnect();
        java.lang.Thread.sleep(8000);
        print("app image loaded");

    }
    mssDebugSession_R5.target.connect();
    //set opstatus back to 0
    mssDebugSession_R5.memory.writeWord(0, opstatus, 0x0); //required to unhalt the program after changes
    mssDebugSession_R5.target.disconnect();
    java.lang.Thread.sleep(8000);

    // All done
    mssDebugSession_R5.terminate()
    debugServer.stop()
    script.traceSetConsoleLevel(TraceLevel.INFO)
    script.traceWrite("Flashing Finished!")
    // Stop logging and exit.
    script.traceEnd();

}

