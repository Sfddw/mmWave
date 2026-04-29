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
    var mssImage = currentDir + "\\..\\..\\prebuilt_binaries\\xwr68xx_jtagflasher.xer4f";
    var ImageToFlash = currentDir + "\\xwr68xx_mmw_demo.bin";
    var gelFile = currentDir + "\\IWR6843_mss.gel";

    print("********************************************************");
    print("********* Flash MetaImage to IWR6843 over JTAG *********");
    print("********************************************************");

    print("MetaImage File: " + ImageToFlash);

    // Create our scripting environment object - which is the main entry point into any script and
    // the factory for creating other Scriptable ervers and Sessions
    var script = ScriptingEnvironment.instance()

    // Create a log file in the current directory to log script execution
    script.traceBegin(currentDir + "MSS_MasterLog.xml", "DefaultStylesheet.xsl")

    // Set our TimeOut
    script.setScriptTimeout(15000)

    // Log everything
    script.traceSetConsoleLevel(TraceLevel.INFO)
    script.traceSetFileLevel(TraceLevel.ALL)

    // Get the Debug Server and start a Debug Session
    debugServer = script.getServer("DebugServer.1")
    debugServer.setConfig(currentDir + "\\IWR6843.ccxml")
    mssDebugSession = debugServer.openSession("*", "Cortex_R4_0")

    // Connect to target
    mssDebugSession.target.connect();

    // Call GEL function
    mssDebugSession.expression.evaluate("mssEclipse()");
    mssDebugSession.expression.evaluate("mssSetSharedMem()");

    // Do the MSS eclipsing if sFlash doesn't have anything and it's running from ROM
    var spare3Reg = 0xFFFFE1F8;
    var spare3RegVal = 0;
    var SOFTRST3 = 0xFFFFFF0C;
    var SOFTRST3Val = ((mssDebugSession.memory.readWord(0, SOFTRST3) & 0xFFFFFF00) | 0x000000AD);
    
    // Switch Off Watchdog
    mssDebugSession.memory.writeWord(0, SOFTRST3, SOFTRST3Val);

    // reset CORE
    mssDebugSession.target.reset();

    //Load the program
    mssDebugSession.memory.loadProgram(mssImage);
    print("Connected and loaded dbg image to MSS core");

    java.lang.Thread.sleep(2000);
    mssDebugSession.target.disconnect();
    java.lang.Thread.sleep(3000);

    mssDebugSession.target.connect();

    spare3RegVal = mssDebugSession.memory.readWord(0, spare3Reg);
    print("SPARE3REG Value: " + spare3RegVal);

    // Write file content to L3+128KB offset (as ES2.0 L3 starting 128KB is not accessible)
    mssDebugSession.memory.loadRaw(0, 0x51020000, ImageToFlash, 32, false);
    print("MetaImage loaded to L3 memory ");

    mssDebugSession.memory.writeWord(0, spare3Reg, 0x00000000);

    mssDebugSession.target.disconnect();
    java.lang.Thread.sleep(8000);
    mssDebugSession.target.connect();
    spare3RegVal = mssDebugSession.memory.readWord(0, spare3Reg);
    if (spare3RegVal == 1431655765) {
        print("MetaImage is flashed successfully to device over JTAG.");
    }
    else {
        print("MetaImage flashing is failed!!");
    }

    // All done
    mssDebugSession.terminate()
    debugServer.stop()
    script.traceSetConsoleLevel(TraceLevel.INFO)
    script.traceWrite("Flashing Finished!")
    // Stop logging and exit.
    script.traceEnd();
}
