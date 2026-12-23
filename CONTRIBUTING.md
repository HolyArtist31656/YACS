# Contributing to YACS

Thank you for helping. Small fixes to the documentation are as welcome as code.

## What belongs here

- **YACS**: CAD and URDF files, collisions, tipping, tire grip, balls in flight, and sensors other than cameras.
- **YALL**: Simulation of cameras and AprilTags. Do not add it here.
- **YAMS**: Arms, elevators and other mechanisms. YACS only reads their poses.

## Build and test

You need Java 25 and Python 3.10 or newer. From the main folder of the repository, run:

```sh
cd vendordep
sh ./gradlew spotlessApply
sh ./gradlew spotlessCheck build test generateVendordepJson javadoc
```

On Windows, use `.\gradlew` in place of `sh ./gradlew`. `spotlessApply` formats the Java code for you.

If you changed an exporter in `tools/`, also run this from the main folder:

```sh
python3 -m unittest discover -s tools/onshape-exporter -p "test_*.py"
python3 -m unittest discover -s tools/onshape-field-exporter -p "test_*.py"
```

## Check the documentation

CI runs this script. You can run it from the main folder too. On Windows, use Git Bash:

```sh
sh scripts/check-docs-and-vendordep.sh
```

It looks for these problems:

- **Characters**: Only plain ASCII is allowed, so no long dashes and no curly quotes.
- **Links**: Every link and image must exist, and every page must be in its `SUMMARY.md`.
- **Tutorials**: At most 1200 words.
- **Names**: Write `SystemCore`, and use the package `first.robot` in examples.
- **Pictures**: SVG files must not load anything from the internet. Edit the file in `docs/.gitbook/assets/`, then copy it to the `.gitbook/assets/` folder of each space that uses it.

## Open a pull request

1. Create a branch. Put only one change in it.
2. Add a test if you change what the code does.
3. If you add a public class or method, add it to its page in `docs/api-reference/` and to `docs/changelog/README.md`.
4. Open the pull request against `main`.
