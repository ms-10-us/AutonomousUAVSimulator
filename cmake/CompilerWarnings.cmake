function(sim_apply_warnings target)
target_compile_options(${target} PRIVATE
-Wall -Wextra -Wpedantic
-Wnon-virtual-dtor -Wold-style-cast
-Wcast-align -Wunused -Woverloaded-virtual
-Wconversion -Wsign-conversion
-Wnull-dereference -Wdouble-promotion
-Wformat=2
)
if(SIM_WERROR)
target_compile_options(${target} PRIVATE -Werror)
endif()
endfunction()