# SDK stand-ins for computer tests

`sdk/` holds tiny stand-ins for the few FTC SDK classes that robot-code helpers touch, so those
helpers can be tested on a laptop with plain Java (`tools/test-pollen-sequence.sh`, run by
`bash tools/ftc.sh test`). `tests/` holds the tests that use them.

- Only the methods our code calls are here, with the SDK's own names and signatures (checked
  against the SDK source mirror `OpenFTC/Extracted-RC`, v11.0). Anything extra is marked in its file.
- This folder is **not** a Gradle source folder: the robot build and Android Studio's unit tests
  never see it, so the stand-ins can never replace the real SDK.
- A test here proves the helper's logic, not the hardware. The Gradle build and the robot are
  still the real checks.

To test another helper: add the SDK methods it calls to `sdk/` (same signatures as the SDK), write
`tests/.../SomethingTest.java` with a `main` that throws on failure, and add it to the stand-in
lines in `tools/test-pollen-sequence.sh`.
