#!/usr/bin/env python3
"""Regenerate rmw_rose_cpp/src/rmw_stubs.cpp against the installed ROS 2 rmw
headers. Run on the target machine so signatures match the exact distribution.

Usage: python3 scripts/gen_stubs.py /opt/ros/jazzy/include/rmw \
                 rmw_rose_cpp/src/rmw_stubs.cpp

The IMPL set below must match the functions defined in the hand-written
rmw_*.cpp files; those are skipped here to avoid double definitions. The set of
functions an rmw implementation owns follows rmw_fastrtps.
"""
import sys, re, glob, os

IMPL = set('''
rmw_get_implementation_identifier rmw_get_serialization_format
rmw_init rmw_shutdown rmw_context_fini
rmw_init_options_init rmw_init_options_copy rmw_init_options_fini
rmw_create_node rmw_destroy_node rmw_node_get_graph_guard_condition
rmw_create_publisher rmw_destroy_publisher rmw_publisher_get_actual_qos
rmw_publisher_count_matched_subscriptions
rmw_publisher_assert_liveliness rmw_publisher_wait_for_all_acked
rmw_init_publisher_allocation rmw_fini_publisher_allocation
rmw_create_subscription rmw_destroy_subscription
rmw_subscription_count_matched_publishers rmw_subscription_get_actual_qos
rmw_init_subscription_allocation rmw_fini_subscription_allocation
rmw_publish rmw_take rmw_take_with_info
rmw_create_wait_set rmw_destroy_wait_set rmw_wait
rmw_create_guard_condition rmw_destroy_guard_condition rmw_trigger_guard_condition
rmw_count_publishers rmw_count_subscribers
rmw_get_topic_names_and_types rmw_get_node_names rmw_get_node_names_with_enclaves
rmw_get_gid_for_publisher rmw_compare_gids_equal
rmw_qos_profile_check_compatible rmw_feature_supported
'''.split())

# Functions an rmw implementation must define (follows rmw_fastrtps). Keep in
# sync if the distribution adds/removes implementation-owned functions.
MUST = set('''
rmw_borrow_loaned_message rmw_client_request_publisher_get_actual_qos
rmw_client_response_subscription_get_actual_qos rmw_client_set_on_new_response_callback
rmw_count_clients rmw_count_services rmw_create_client rmw_create_service
rmw_deserialize rmw_destroy_client rmw_destroy_service rmw_event_set_callback
rmw_event_type_is_supported rmw_get_client_names_and_types_by_node
rmw_get_gid_for_client rmw_get_publisher_names_and_types_by_node
rmw_get_publishers_info_by_topic rmw_get_serialized_message_size
rmw_get_service_names_and_types rmw_get_service_names_and_types_by_node
rmw_get_subscriber_names_and_types_by_node rmw_get_subscriptions_info_by_topic
rmw_network_flow_endpoint_array_fini rmw_publish_loaned_message
rmw_publish_serialized_message rmw_publisher_event_init
rmw_publisher_get_network_flow_endpoints rmw_return_loaned_message_from_publisher
rmw_return_loaned_message_from_subscription rmw_send_request rmw_send_response
rmw_serialization_support_init rmw_serialize rmw_service_request_subscription_get_actual_qos
rmw_service_response_publisher_get_actual_qos rmw_service_server_is_available
rmw_service_set_on_new_request_callback rmw_set_log_severity
rmw_subscription_event_init rmw_subscription_get_content_filter
rmw_subscription_get_network_flow_endpoints rmw_subscription_set_content_filter
rmw_subscription_set_on_new_message_callback rmw_take_dynamic_message
rmw_take_dynamic_message_with_info rmw_take_event rmw_take_loaned_message
rmw_take_loaned_message_with_info rmw_take_request rmw_take_response
rmw_take_sequence rmw_take_serialized_message rmw_take_serialized_message_with_info
'''.split())

def parse(hdr_dir):
    sigs={}
    for hf in glob.glob(os.path.join(hdr_dir,"*.h")):
        txt=open(hf).read()
        txt=re.sub(r'/\*.*?\*/','',txt,flags=re.S); txt=re.sub(r'//[^\n]*','',txt)
        for m in re.finditer(r'RMW_PUBLIC\s+(?:RMW_WARN_UNUSED\s+)?([A-Za-z_][A-Za-z0-9_ \*]*?)\s*\n\s*(rmw_[a-z0-9_]+)\s*\(([^;]*?)\)\s*;',txt,flags=re.S):
            ret,name,params=m.group(1).strip(),m.group(2).strip(),re.sub(r'\s+',' ',m.group(3).strip())
            sigs.setdefault(name,(ret,params))
    return sigs

def body(ret):
    r=ret.replace(" ","")
    if r=="void": return "  // no-op"
    if r.endswith("*"): return "  return nullptr;"
    if r=="bool": return "  return false;"
    if r=="size_t": return "  return 0u;"
    return "  return RMW_RET_UNSUPPORTED;"

def voids(params):
    if params.strip() in ("","void"): return ""
    d=0;c="";parts=[]
    for ch in params:
        if ch in "(<": d+=1
        if ch in ")>": d-=1
        if ch=="," and d==0: parts.append(c);c=""
        else: c+=ch
    if c.strip(): parts.append(c)
    o=[]
    for p in parts:
        p=p.strip()
        m=re.search(r'([A-Za-z_][A-Za-z0-9_]*)\s*$',p.replace('*',' * ').replace('[',' ['))
        if m and p!="void": o.append(f"  (void){m.group(1)};")
    return "\n".join(o)

def main():
    hdr_dir=sys.argv[1] if len(sys.argv)>1 else "/opt/ros/jazzy/include/rmw"
    out=sys.argv[2] if len(sys.argv)>2 else "rmw_rose_cpp/src/rmw_stubs.cpp"
    sigs=parse(hdr_dir)
    names=[n for n in sorted(MUST) if n not in IMPL and n in sigs]
    H='#include "rmw/rmw.h"\n#include "rmw/types.h"\n#include "rmw/event.h"\n#include "rmw/serialized_message.h"\n#include "rmw/get_topic_endpoint_info.h"\n#include "rmw/get_node_info_and_types.h"\n#include "rmw/get_service_names_and_types.h"\n#include "rmw/network_flow_endpoint_array.h"\n#include "rmw/dynamic_message_type_support.h"\n\nextern "C"\n{\n\n'
    b=[H]
    for n in names:
        ret,params=sigs[n]
        b.append(f"{ret}\n{n}({params})\n{{\n{voids(params)}\n{body(ret)}\n}}\n")
    b.append('\n}  // extern "C"\n')
    open(out,"w").write("".join(b))
    print(f"wrote {out}: {len(names)} stubs")

if __name__=="__main__": main()
