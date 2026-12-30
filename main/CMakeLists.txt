idf_component_register(
    SRCS
        "main.cpp"
        "wake_word.cpp"
    INCLUDE_DIRS
        "."
)
target_add_binary_data(${COMPONENT_LIB} "hey_supernova.tflite" BINARY)
