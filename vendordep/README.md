# YACS library project

This folder builds the YACS vendordep. If you only want to use YACS, read [Install YACS](../docs/documentation/tutorials/install-yacs.md) instead.

The Java code is in [`yacsim/java`](../yacsim/java), and its tests are in `src/test`.

## Build it

Open this folder in the VS Code that came with WPILib 2027, or use a terminal. You need Java 25.

```sh
# Format the code, build it, run every test and create the Javadoc
sh ./gradlew spotlessApply build test javadoc

# Write the library to build/maven/releases and the vendordep to build/vendordeps
sh ./gradlew publish generateVendordepJson
```

On Windows, use `.\gradlew` in place of `sh ./gradlew`. If Gradle does not find Java 25, add the Java folder of WPILib:

```powershell
.\gradlew build "-Dorg.gradle.java.home=C:\Users\Public\wpilib\2027_alpha7\jdk"
```

## Where releases go

- **Vendordep**: `https://holyartist31656.github.io/YACS/vendordeps/yacsim_commands3.json`
- **Maven repository**: `https://holyartist31656.github.io/YACS/maven/releases/`
- **Javadoc**: [holyartist31656.github.io/YACS/javadoc](https://holyartist31656.github.io/YACS/javadoc/)
