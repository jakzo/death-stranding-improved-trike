# Domain suites share fixtures; no live game or game files are required.
foreach(domain IN ITEMS balance bridge feedback modes production rider sidehill steering terrain controls)
  add_executable(${domain}_test ${domain}_test.cpp)
  target_link_libraries(${domain}_test PRIVATE project_options)
  add_test(NAME ${domain} COMMAND ${domain}_test)
endforeach()
foreach(domain IN ITEMS hook input_host)
  add_executable(${domain}_test ${domain}_test.cpp)
  target_link_libraries(${domain}_test PRIVATE project_options minhook user32)
  add_test(NAME ${domain} COMMAND ${domain}_test)
endforeach()
set_tests_properties(balance bridge feedback modes production rider sidehill steering terrain controls hook input_host PROPERTIES TIMEOUT 90)

add_executable(runtime_smoke_test runtime_smoke_test.cpp)
target_link_libraries(runtime_smoke_test PRIVATE project_options)
add_dependencies(runtime_smoke_test DSDevHost DSDevInputHost DSDevConstraintHost DSDevPoseHost DSDevImpactHost TrikePhysics ScreenAspect)
add_test(NAME runtime_smoke COMMAND runtime_smoke_test
  $<TARGET_FILE:DSDevHost> $<TARGET_FILE:DSDevInputHost> $<TARGET_FILE:DSDevConstraintHost>
  $<TARGET_FILE:DSDevPoseHost> $<TARGET_FILE:DSDevImpactHost> $<TARGET_FILE:TrikePhysics> $<TARGET_FILE:ScreenAspect>)
set_tests_properties(runtime_smoke PROPERTIES TIMEOUT 15)
