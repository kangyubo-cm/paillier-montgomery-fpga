# ============================================================
# package_kernel.tcl  (Vivado 2022.2) - IPX-CORRECT VERSION
# RTL kernel packaging for Vitis (.xo)
# Kernel: krnl_paillier
# Expected inferred busifs:
#   - S_AXI_CONTROL (AXI4-Lite)
#   - m_axi_gmem    (AXI4 master)
#   - ap_clk, ap_rst_n
# ============================================================

set proj_name "krnl_paillier_pack"
set top_name  "krnl_paillier"
set rtl_dir   "./rtl"
set out_dir   "./pack_out"
set ip_dir    "${out_dir}/ip"
set xo_path   "${out_dir}/${top_name}.xo"
set kernel_xml "./kernel.xml"

# Any part is ok for packaging
set part_name "xc7z020clg400-1"

file mkdir $out_dir
file mkdir $ip_dir

catch { close_project }
catch { file delete -force "${out_dir}/${proj_name}" }

create_project -force $proj_name $out_dir -part $part_name
set_property simulator_language Mixed [current_project]

add_files -norecurse [list \
  "${rtl_dir}/krnl_paillier.sv" \
  "${rtl_dir}/paillier_hadd.v" \
  "${rtl_dir}/montgomery_mul.v" \
]
set_property top $top_name [current_fileset]
update_compile_order -fileset sources_1

# Package as kernel IP
ipx::package_project \
  -root_dir $ip_dir \
  -vendor xilinx.com \
  -library kernel \
  -taxonomy /KernelIP \
  -import_files \
  -set_current true

set core [ipx::current_core]
set_property name $top_name $core
set_property sdx_kernel true $core
set_property sdx_kernel_type rtl $core

# Infer bus interfaces
ipx::infer_bus_interfaces $core

# ------------------------------------------------------------
# Helper procs: set bus parameter correctly (NOT set_property)
# ------------------------------------------------------------
proc ensure_bus_param {busif param} {
  set p [ipx::get_bus_parameters $param -of_objects $busif]
  if {$p eq ""} {
    ipx::add_bus_parameter $param $busif
    set p [ipx::get_bus_parameters $param -of_objects $busif]
  }
  return $p
}

proc set_bus_param {busif param value} {
  set p [ensure_bus_param $busif $param]
  if {$p ne ""} {
    set_property value $value $p
  }
}

# ------------------------------------------------------------
# 1) Explicitly associate AXI busifs with ap_clk
# ------------------------------------------------------------
foreach busif_name {S_AXI_CONTROL m_axi_gmem} {
  set busif_obj [ipx::get_bus_interfaces $busif_name -of_objects $core]
  if {$busif_obj eq ""} {
    puts "ERROR: bus interface '$busif_name' not found. Check top port naming."
    exit 1
  }
  ipx::associate_bus_interfaces -busif $busif_name -clock ap_clk $core
}

# ------------------------------------------------------------
# 2) Add/set FREQ_HZ on AXI interfaces (stops 19-3158 warnings)
#    250MHz is fine for metadata
# ------------------------------------------------------------
set axi_freq 250000000
set s_axi_obj [ipx::get_bus_interfaces S_AXI_CONTROL -of_objects $core]
set m_axi_obj [ipx::get_bus_interfaces m_axi_gmem    -of_objects $core]
set_bus_param $s_axi_obj FREQ_HZ $axi_freq
set_bus_param $m_axi_obj FREQ_HZ $axi_freq

# ------------------------------------------------------------
# 3) Set ap_clk ASSOCIATED_BUSIF / ASSOCIATED_RESET as bus params
#    (stops 19-5661 warnings, helps VPL)
# ------------------------------------------------------------
set clk_obj [ipx::get_bus_interfaces ap_clk -of_objects $core]
if {$clk_obj ne ""} {
  set_bus_param $clk_obj ASSOCIATED_BUSIF "S_AXI_CONTROL:m_axi_gmem"
  set_bus_param $clk_obj ASSOCIATED_RESET "ap_rst_n"
}

# ------------------------------------------------------------
# Save and archive core
# NOTE: ipx::archive_core in your Vivado does NOT support -force
# ------------------------------------------------------------
ipx::save_core $core

set zip_path "${ip_dir}/${top_name}.zip"
catch { file delete -force $zip_path }
ipx::archive_core $zip_path $core

# Package XO
package_xo -force \
  -xo_path $xo_path \
  -kernel_name $top_name \
  -ip_directory $ip_dir \
  -kernel_xml $kernel_xml

puts "DONE. XO generated at: $xo_path"
exit
