add_library(bumi_policy_sim SHARED policy_bridge.cpp)
target_link_libraries(bumi_policy_sim PRIVATE bumi_policy)
set_target_properties(bumi_policy_sim PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
target_link_options(bumi_policy_sim PRIVATE "LINKER:--exclude-libs,ALL")
