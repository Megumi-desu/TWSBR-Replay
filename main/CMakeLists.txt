idf_component_register(SRCS "main.c" "replay_pred.c"
                       INCLUDE_DIRS "."
                       REQUIRES twsbr_platform twsbr_logger)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wdouble-promotion)
