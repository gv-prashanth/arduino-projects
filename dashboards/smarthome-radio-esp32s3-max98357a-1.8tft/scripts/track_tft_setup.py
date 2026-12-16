"""Track TFT_eSPI settings supplied through the compiler's forced include."""

Import("env")


def track_tft_setup(build_env, source):
    object_file = build_env.Object(source)
    build_env.Depends(object_file, [
        build_env.File("$PROJECT_DIR/RadioTftSetup.h"),
        build_env.File("$PROJECT_DIR/DisplayProfile.h"),
    ])
    return object_file


env.AddBuildMiddleware(track_tft_setup, "*/TFT_eSPI.cpp")
