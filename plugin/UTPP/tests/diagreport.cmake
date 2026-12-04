# ---- diagnostic report file (src/DiagReport.hpp text logic, src/DiagReportRuntime.cpp writer) and the relative-path helpers of src/CommonUtil.hpp.
utpp_test_exe(utpp_diag_report_test tests/DiagReportTest.cpp src/DiagReportRuntime.cpp src/DiagReportRuntime.hpp src/DiagReport.hpp src/CommonUtil.hpp
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX LIBS bcrypt)
add_test(NAME utpp_diag_report_test COMMAND utpp_diag_report_test "${CMAKE_BINARY_DIR}/diag-report-test")
