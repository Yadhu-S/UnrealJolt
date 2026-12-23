// Fill out your copyright notice in the Description page of Project Settings.

using System;
using System.Diagnostics;
using System.IO;
using System.Text;
using UnrealBuildTool;
using System.Linq;
using System.Text.RegularExpressions;


public class UnrealJoltLibrary : ModuleRules
{

	public static void AddUnrealJoltLibraryDefinitions(ModuleRules InModule, ReadOnlyTargetRules InTarget)
	{
		// Now add the Jolt macros on the Module: for well-formed ABI ---
		// Available defines https://jrouwe.github.io/JoltPhysics/md__build_2_r_e_a_d_m_e.html#autotoc_md70
		InModule.PublicDefinitions.Add("JPH_DOUBLE_PRECISION");
		InModule.PublicDefinitions.Add("JPH_CROSS_PLATFORM_DETERMINISTIC");
		InModule.PublicDefinitions.Add("JPH_OBJECT_LAYER_BITS=32");
		InModule.PublicDefinitions.Add("JPH_OBJECT_STREAM");

		// Linux builds Jolt as a shared library (see BUILD_SHARED_LIBS=ON).
		// Jolt hides all symbols by default in that mode and only exports those
		// marked JPH_EXPORT — which the headers gate on this define.
		if (InTarget.Platform == UnrealTargetPlatform.Linux)
		{
			InModule.PublicDefinitions.Add("JPH_SHARED_LIBRARY");
		}

		if (InTarget.Configuration == UnrealTargetConfiguration.Debug ||
		    InTarget.Configuration == UnrealTargetConfiguration.DebugGame)
		{
			InModule.PublicDefinitions.Add("_DEBUG=1");
			InModule.PublicDefinitions.Add("JPH_DEBUG_RENDERER");
			InModule.PublicDefinitions.Add("JPH_ENABLE_ASSERTS");
			if (InTarget.Platform == UnrealTargetPlatform.Win64) // Windows specific option
			{
				InModule.PublicDefinitions.Add("JPH_FLOATING_POINT_EXCEPTIONS_ENABLED");
			}
		}
		else if (InTarget.Configuration == UnrealTargetConfiguration.Development)
		{
			InModule.PublicDefinitions.Add("JPH_DEBUG_RENDERER");
			if (InTarget.Platform == UnrealTargetPlatform.Win64) // Windows specific option
			{
				InModule.PublicDefinitions.Add("JPH_FLOATING_POINT_EXCEPTIONS_ENABLED");
			}
		}
		else
		{
			InModule.PublicDefinitions.Add("JPH_NO_DEBUG");
		}
	}
	
	private void BuildJolt(string BuildType, ReadOnlyTargetRules Target)
	{

		var ThirdPartyJoltPath = Path.Combine(ModuleDirectory, "JoltPhysics");
		var ModulePath = Path.Combine( ModuleDirectory, "JoltPhysics", "Build");
		var JoltBuildDir = MBuildUtils.GetJoltBuildDir(ModuleDirectory, Target);
		var EngineDir = Path.GetFullPath(Target.RelativeEnginePath);;

		Console.WriteLine("Jolt third party directory: " + ThirdPartyJoltPath);
		//-- Generation step
		string cmakeGeneratorType;
		var buildTypeGenerator = "";
		var buildTypeCompilator = "";
		var cmakeOptions = "";
		var enableIPO = Target.Type != TargetType.Editor;

		// NOTE: for big worlds, larger than 5KM. https://jrouwe.github.io/JoltPhysics/index.html#big-worlds 
		cmakeOptions += " -DDOUBLE_PRECISION=ON"; 
		cmakeOptions += " -DCROSS_PLATFORM_DETERMINISTIC=ON ";
		cmakeOptions += " -DOBJECT_LAYER_BITS=32 ";
		cmakeOptions += $" -DINTERPROCEDURAL_OPTIMIZATION={(enableIPO ? "ON" : "OFF")} ";
		cmakeOptions += " -DCMAKE_EXPORT_COMPILE_COMMANDS=ON ";
		cmakeOptions += " -DTARGET_SAMPLES=OFF ";
		cmakeOptions += " -DTARGET_HELLO_WORLD=OFF";
		cmakeOptions += " -DTARGET_VIEWER=OFF ";
		cmakeOptions += " -DTARGET_UNIT_TESTS=OFF ";
		cmakeOptions += " -DTARGET_PERFORMANCE_TEST=OFF ";

		// NOTE: AVX is turned OFF in unreal engine, so this need to be OFF in Jolt to properly load the lib.
		cmakeOptions += " -DUSE_AVX=OFF ";
		cmakeOptions += " -DUSE_AVX2=OFF ";
		cmakeOptions += " -DUSE_F16C=OFF ";
		cmakeOptions += " -DENABLE_OBJECT_STREAM=ON ";


		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			cmakeGeneratorType = "\"Visual Studio 17 2022\"";
			var extraCmakeCxxFlags = "";
			switch (BuildType)
			{
				case "Debug":
					cmakeOptions += " -DDEBUG_RENDERER_IN_DISTRIBUTION=ON ";
					cmakeOptions += " -DPROFILER_IN_DISTRIBUTION=OFF ";
					cmakeOptions += " -DPROFILER_IN_DEBUG_AND_RELEASE=OFF ";
					extraCmakeCxxFlags += "/D_ITERATOR_DEBUG_LEVEL=0";
					buildTypeCompilator = "--config Debug";
					break;
				case "Release":
					cmakeOptions += " -DDEBUG_RENDERER_IN_DISTRIBUTION=ON ";
					cmakeOptions += " -DPROFILER_IN_DISTRIBUTION=OFF ";
					cmakeOptions += " -DPROFILER_IN_DEBUG_AND_RELEASE=OFF ";
					buildTypeCompilator = "--config Release";
					break;
				default:
					buildTypeCompilator = "--config Distribution";
					break;
			}

			cmakeOptions += " -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreadedDLL";
			// This is needed to make sure the library generated is not a Static Library MT (but it's 'MD')
			// making it compatible with Unreal.
			cmakeOptions += " -DUSE_STATIC_MSVC_RUNTIME_LIBRARY=0";
			cmakeOptions += $" -DCMAKE_CXX_FLAGS=\"/fp:precise {extraCmakeCxxFlags}\"";
		}
		else if (Target.Platform == UnrealTargetPlatform.Mac)
		{
			cmakeGeneratorType = "\"Unix Makefiles\"";
			// Build for M1/M2/M3 processors.
			cmakeOptions += " -DCMAKE_OSX_ARCHITECTURES=\"arm64\" ";
			cmakeOptions += " -DCMAKE_OSX_DEPLOYMENT_TARGET=\"11.0\" ";
			cmakeOptions += " -DBUILD_SHARED_LIBS=ON ";
			switch (BuildType)
			{
				case "Debug":
					cmakeOptions += " -DDEBUG_RENDERER_IN_DISTRIBUTION=ON ";
					buildTypeGenerator = " -DCMAKE_CONFIGURATION_TYPES=Debug";
					break;
				case "Release":
					cmakeOptions += " -DDEBUG_RENDERER_IN_DISTRIBUTION=ON ";
					buildTypeGenerator = " -DCMAKE_CONFIGURATION_TYPES=Release";
					break;
				default:
					buildTypeGenerator = "-DCMAKE_CONFIGURATION_TYPES=Distribution ";
					break;
			}
		}
		else if (Target.Platform == UnrealTargetPlatform.Linux)
		{

			cmakeGeneratorType = "\"Unix Makefiles\"";
			// Build Jolt as a shared library on Linux so every consuming .so
			// resolves JPH symbols through a single libJolt.so at runtime. A
			// static libJolt.a gets pulled into each dependent .so's link and
			// duplicates Jolt's static ctors (e.g. Body.cpp's sFixedToWorldShape),
			// tripping JPH::RefTarget::SetEmbedded during dlopen.
			cmakeOptions += " -DBUILD_SHARED_LIBS=ON ";
			cmakeOptions += " -DCMAKE_POSITION_INDEPENDENT_CODE=ON ";
			cmakeOptions += " -DGENERATE_DEBUG_SYMBOLS=ON";
			var toolChain = MBuildUtils.GetLatestBundledClangToolchain(EngineDir);
			cmakeOptions += " -DCMAKE_SYSROOT=\"" + toolChain + "/x86_64-unknown-linux-gnu\" ";
			cmakeOptions += " -DCMAKE_CXX_COMPILER=\"" + toolChain + "/x86_64-unknown-linux-gnu/bin/clang++\" ";
			// -ffp-model=precise sets -ffp-contract=on internally; -ffp-contract=off overrides it intentionally (required for
			// cross-platform determinism). Clang 16+ warns about this override, so suppress it with -Wno-overriding-option.
			// UE 5.7+: LibCxx moved from Engine/Source/ThirdParty/Unix/LibCxx into the toolchain bundle itself.
			var legacyLibCxxPath = Path.Combine(EngineDir, "Source", "ThirdParty", "Unix", "LibCxx", "include");
			string libCxxIncludes;
			if (Directory.Exists(legacyLibCxxPath))
			{
				libCxxIncludes = "-I " + EngineDir + "Source/ThirdParty/Unix/LibCxx/include/ -I " + EngineDir + "Source/ThirdParty/Unix/LibCxx/include/c++/v1/";
			}
			else
			{
				libCxxIncludes = "-I " + toolChain + "/x86_64-unknown-linux-gnu/include/ -I " + toolChain + "/x86_64-unknown-linux-gnu/include/c++/v1/";
			}
			cmakeOptions += " -DCMAKE_CXX_FLAGS=\"-ffp-model=precise -ffp-contract=off -Wno-overriding-option -nostdinc++ " + libCxxIncludes + "\" ";
			switch (BuildType)
			{
				case "Debug":
					cmakeOptions += " -DUSE_ASSERTS=ON " ;
					cmakeOptions += " -DDEBUG_RENDERER_IN_DISTRIBUTION=ON ";
					cmakeOptions += " -DPROFILER_IN_DEBUG_AND_RELEASE=OFF ";
					cmakeOptions += " -DCMAKE_EXPORT_COMPILE_COMMANDS=ON ";
					buildTypeGenerator = "-DCMAKE_BUILD_TYPE=Debug";
					break;
				case "Release":
					cmakeOptions += " -DUSE_ASSERTS=ON " ;
					cmakeOptions += " -DDEBUG_RENDERER_IN_DISTRIBUTION=ON ";
					cmakeOptions += " -DPROFILER_IN_DEBUG_AND_RELEASE=OFF ";
					cmakeOptions += " -DCMAKE_EXPORT_COMPILE_COMMANDS=ON ";
					buildTypeGenerator = "-DCMAKE_BUILD_TYPE=Release";
					break;
				default:
					buildTypeGenerator = "-DCMAKE_BUILD_TYPE=Distribution ";
					break;
			}
		}else
		{
			Console.WriteLine("[ERROR] You are trying to build Jolt on an unsupported platform: `" + Target.Platform);
			return;
		}


		var generateCommand = "";
		generateCommand += MBuildUtils.GetCMakeExe() + " ";
		generateCommand += " -S " + Path.Combine(ThirdPartyJoltPath, "Build") + " ";
		generateCommand += "-B " + JoltBuildDir + " ";
		generateCommand += "-G " + cmakeGeneratorType + " ";
		generateCommand += buildTypeGenerator;
		generateCommand += cmakeOptions;
		var configureCode = MBuildUtils.ExecuteCommandSync(generateCommand,Path.GetFullPath(ModulePath));
		if (configureCode != 0)
		{
			Console.WriteLine("Jolt lib configure CMake project failed with code: " + configureCode);
			return;
		}
		// Compilation step
		var buildCommand = "";
		buildCommand += MBuildUtils.GetCMakeExe() + " ";
		buildCommand += " --build " + JoltBuildDir + " ";
		buildCommand += " -j " + Environment.ProcessorCount + " ";
		buildCommand += buildTypeCompilator;


		var buildExitCode = MBuildUtils.ExecuteCommandSync (buildCommand, Path.GetFullPath(ModulePath));
		if (buildExitCode != 0)
		{
			Console.WriteLine("Jolt lib build failed with code: " + buildExitCode);
		}
	}

	public UnrealJoltLibrary(ReadOnlyTargetRules Target) : base(Target)
	{
		// DOC: https://docs.unreal engine.com/4.27/en-US/Production Pipelines/BuildTools/UnrealBuild Tool/Third Party Libraries/
		// Useful resource: https://github.com/caseymcc/UE4CMake/
		// The ModuleType. External setting tells the engine not to look for (or compile) source code.
		string JoltBuildDir = MBuildUtils.GetJoltBuildDir(ModuleDirectory, Target);
		string ThirdPartyJoltPath= Path.Combine(ModuleDirectory, "JoltPhysics");
		Type = ModuleType.External;
		string buildType;
		if (Target.Configuration == UnrealTargetConfiguration.Debug ||
				Target.Configuration == UnrealTargetConfiguration.DebugGame)
		{
			buildType = "Debug";
		}
		else if (Target.Configuration == UnrealTargetConfiguration.Development)
		{
			buildType = "Release";
		}
		else
		{
			buildType = "Distribution";
		}

		BuildJolt(buildType, Target);
		// Specify these files should trigger a rebuild
		ExternalDependencies.Add(Path.Combine(ThirdPartyJoltPath, "Jolt"));
		//--- Now add the Jolt include paths
		PublicIncludePaths.Add(ThirdPartyJoltPath);
		AddUnrealJoltLibraryDefinitions(this, Target);

		Console.WriteLine($"Building Jolt: {buildType}");

		// --- Now it's time to link the compiler library
		//
		// Windows: Jolt has no dllexport annotations, so every consuming DLL
		// needs its own copy of Jolt.lib statically linked in.
		//
		// Linux: Jolt is built as a shared library (see BUILD_SHARED_LIBS=ON
		// above) so every consuming .so links against one libJolt.so, keeping
		// Jolt's static state (Factory, allocators, Body.cpp ctors) unique at
		// runtime. Static linking on Linux would duplicate those across every
		// dependent .so and crash during dlopen.
		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			string libPath;
			switch (buildType)
			{
				case "Debug":
					libPath = Path.Combine(JoltBuildDir, "Debug", "Joltd.lib");
					break;
				case "Release":
					libPath = Path.Combine(JoltBuildDir, "Release", "Jolt.lib");
					break;
				default:
					libPath = Path.Combine(JoltBuildDir, "Distribution", "Jolt.lib");
					break;
			}
			PublicAdditionalLibraries.Add(libPath);
		}
		else if (Target.Platform == UnrealTargetPlatform.Mac)
		{
			PublicAdditionalLibraries.Add(Path.Combine(JoltBuildDir, "libJolt.a"));
		}
		else if (Target.Platform == UnrealTargetPlatform.Linux)
		{
			// Use -L + -lJolt so the library search path propagates to every
			// transitive consumer (PublicAdditionalLibraries with a full path
			// only flows to direct dependents, leaving downstream modules
			// unable to find libJolt.so when they pull in other archives that
			// reference JPH symbols).
			PublicSystemLibraryPaths.Add(JoltBuildDir);
			PublicSystemLibraries.Add("Jolt");
			PublicRuntimeLibraryPaths.Add(JoltBuildDir);
			RuntimeDependencies.Add(Path.Combine(JoltBuildDir, "libJolt.so"));
		}
	}
}

// from UE4CMAKE:  https://github.com/caseymcc/UE4CMake/blob/main/Source/CMakeTarget.Build.cs
public class MBuildUtils {
	public static Tuple<string, string> GetExecuteCommandSync()
	{
		string cmd = "";
		string options = "";

		if((BuildHostPlatform.Current.Platform == UnrealTargetPlatform.Win64) 
#if !UE_5_0_OR_LATER
				|| (BuildHostPlatform.Current.Platform == UnrealTargetPlatform.Win32)
#endif//!UE_5_0_OR_LATER
		  )
		{
			cmd="cmd.exe";
			options="/c ";
		}
		else if(IsUnixPlatform(BuildHostPlatform.Current.Platform)) 
		{
			cmd="bash";
			options="-c ";
		}
		return Tuple.Create(cmd, options);
	}

	public static int ExecuteCommandSync(string Command, string MModulePath)
	{
		var cmdInfo=GetExecuteCommandSync();

		if(IsUnixPlatform(BuildHostPlatform.Current.Platform)) 
		{
			Command=" \""+Command.Replace("\"", "\\\"")+" \"";
		}

		Console.WriteLine("Calling: "+cmdInfo.Item1+" "+cmdInfo.Item2+Command);

		var processInfo = new ProcessStartInfo(cmdInfo.Item1, cmdInfo.Item2+Command)
		{
			CreateNoWindow=true,
			UseShellExecute=false,
			RedirectStandardError=true,
			RedirectStandardOutput=true,
			WorkingDirectory=MModulePath
		};

		var outputString = new StringBuilder();
		var p = Process.Start(processInfo);

		p.OutputDataReceived+=(_, args) => {outputString.Append(args.Data); Console.WriteLine(args.Data);};
		p.ErrorDataReceived+=(_, args) => {outputString.Append(args.Data); Console.WriteLine(args.Data);};
		p.BeginOutputReadLine();
		p.BeginErrorReadLine();
		p.WaitForExit();

		if(p.ExitCode != 0)
		{
			Console.WriteLine(outputString);
		}
		return p.ExitCode;
	}

	private static bool IsUnixPlatform(UnrealTargetPlatform Platform) {
		return Platform == UnrealTargetPlatform.Linux || Platform == UnrealTargetPlatform.Mac;
	}

	public static string GetCMakeExe()
	{
		var program = "cmake";

		if((BuildHostPlatform.Current.Platform == UnrealTargetPlatform.Win64) 
#if !UE_5_0_OR_LATER
				|| (BuildHostPlatform.Current.Platform == UnrealTargetPlatform.Win32)
#endif//!UE_5_0_OR_LATER
		  )
		{
			program+=".exe";
		}
		return program;
	}

	
	public static string GetJoltBuildDir(string ModuleDirectory, ReadOnlyTargetRules Target)
	{
		string configFolder = "lib";

		// Convert the build configuration enum to string and lower-case it for folder naming.
		switch (Target.Configuration)
		{
			case UnrealTargetConfiguration.Debug:
				configFolder = "lib-debug";
				break;
			case UnrealTargetConfiguration.Development:
				configFolder = "lib-development";
				break;
			case UnrealTargetConfiguration.Shipping:
				configFolder = "lib-shipping";
				break;
			case UnrealTargetConfiguration.Test:
				configFolder = "lib-test";
				break;
			default:
				configFolder = "lib";
				break;
		}

		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			return Path.Combine(ModuleDirectory, configFolder, "Win64");
		}
		else if (Target.Platform == UnrealTargetPlatform.Mac)
		{
			return Path.Combine(ModuleDirectory, configFolder, "Mac");
		}
		else if (Target.Platform == UnrealTargetPlatform.Linux)
		{
			return Path.Combine(ModuleDirectory, configFolder, "Linux");
		}
		return "invalid platform";
	}


	/* Tacky function that chatGPT wrote. Meh... don't care. it works for now
	   basically it finds the toolchain directory for linux systems
	   the clang version will change based on engine version and this will use regex to find it
	   */
	public static string GetLatestBundledClangToolchain(string engineDir)
	{
		string toolchainBase = Path.Combine(engineDir, "Extras", "ThirdPartyNotUE", "SDKs", "HostLinux", "Linux_x64");

		var toolchains = Directory.GetDirectories(toolchainBase)
			.Select(dir => new
					{
					Path = dir,
					Name = Path.GetFileName(dir),
					Match = Regex.Match(Path.GetFileName(dir), @"^v(\d+)_clang-.*$")
					})
		.Where(t => t.Match.Success)
			.OrderByDescending(t => int.Parse(t.Match.Groups[1].Value))
			.ToList();

		if (toolchains.Count == 0)
		{
			throw new BuildException("No Clang toolchain found in: " + toolchainBase);
		}

		return toolchains.First().Path;
	}

}


