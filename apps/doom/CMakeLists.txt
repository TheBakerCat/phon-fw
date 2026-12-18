# apps/doom/CMakeLists.txt — Portable id Tech 1 DOOM Engine + Phon OS HAL Backend

set(PHON_DOOM_ENGINE_SOURCES
    engine/src/am_map.c
    engine/src/d_client.c
    engine/src/d_main.c
    engine/src/f_finale.c
    engine/src/f_wipe.c
    engine/src/g_game.c
    engine/src/global_data.c
    engine/src/hu_lib.c
    engine/src/hu_stuff.c
    engine/src/i_system.c
    engine/src/i_video.c
    engine/src/info.c
    engine/src/lprintf.c
    engine/src/m_bbox.c
    engine/src/m_cheat.c
    engine/src/m_menu.c
    engine/src/m_random.c
    engine/src/p_ceilng.c
    engine/src/p_doors.c
    engine/src/p_enemy.c
    engine/src/p_floor.c
    engine/src/p_genlin.c
    engine/src/p_inter.c
    engine/src/p_lights.c
    engine/src/p_map.c
    engine/src/p_maputl.c
    engine/src/p_mobj.c
    engine/src/p_plats.c
    engine/src/p_pspr.c
    engine/src/p_setup.c
    engine/src/p_sight.c
    engine/src/p_spec.c
    engine/src/p_switch.c
    engine/src/p_telept.c
    engine/src/p_tick.c
    engine/src/p_user.c
    engine/src/r_data.c
    engine/src/r_draw.c
    engine/src/r_hotpath.iwram.c
    engine/src/r_main.c
    engine/src/r_patch.c
    engine/src/r_plane.c
    engine/src/r_things.c
    engine/src/s_sound.c
    engine/src/sounds.c
    engine/src/st_gfx.c
    engine/src/st_lib.c
    engine/src/st_stuff.c
    engine/src/tables.c
    engine/src/v_video.c
    engine/src/version.c
    engine/src/w_wad.c
    engine/src/wi_stuff.c
    engine/src/z_zone.c
)

# Separate third-party id Tech 1 engine library so legacy PrBoom warnings stay
# isolated while our Phon OS integration layer (phon_doom_app) compiles under
# strict -Wall -Wextra -Werror!
add_library(phon_doom_engine STATIC ${PHON_DOOM_ENGINE_SOURCES})

target_include_directories(phon_doom_engine PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/engine/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/engine"
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_definitions(phon_doom_engine PUBLIC
    HAVE_CONFIG_H
    "static_assert=_Static_assert"
)

target_compile_options(phon_doom_engine PRIVATE
    -include stdbool.h
    -Wno-unused-parameter
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-sign-compare
    -Wno-missing-field-initializers
    -Wno-implicit-fallthrough
    -Wno-pointer-sign
    -Wno-char-subscripts
    -Wno-strict-aliasing
    -Wno-tautological-constant-out-of-range-compare
)

target_compile_features(phon_doom_engine PUBLIC c_std_11)

add_library(phon_doom_app STATIC
    src/doom_app.c
    src/phon_doom_sys.c
    src/phon_doom_video.c
    src/phon_doom_input.c
    src/phon_doom_audio.c
    src/phon_doom_wad_data.c
)

target_include_directories(phon_doom_app PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_doom_app PUBLIC
    phon_doom_engine
    phon_hal
    phon_bsp
    phon_board
    phon_drivers
    phon_common_util
    phon_services_boot
)

target_compile_features(phon_doom_app PUBLIC c_std_11)
