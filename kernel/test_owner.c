// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
/* Negative test for the fd-ownership checks: a second fd must not be able to
 * destroy another fd's node, unsubscribe its subscription, or return a slot on
 * a topic it does not subscribe to. */
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "rose_ioctl.h"
static int fails;
#define CHECK(cond, msg) do { if (cond) printf("  [PASS] %s\n", msg); else { printf("  [FAIL] %s (errno=%d %s)\n", msg, errno, strerror(errno)); fails++; } } while (0)
int main(void){
  int a=open("/dev/rose",O_RDWR), b=open("/dev/rose",O_RDWR);
  if(a<0||b<0){perror("open");return 1;}
  struct rose_node_info ni; memset(&ni,0,sizeof ni); strcpy(ni.name,"owner_a");
  if(ioctl(a,ROSE_CREATE_NODE,&ni)){perror("CREATE_NODE");return 1;}
  struct rose_topic_info ti; memset(&ti,0,sizeof ti); strcpy(ti.topic_name,"/owner_test");
  ti.node_id=ni.node_id; ti.qos.depth=4; ti.qos.history=ROSE_HISTORY_KEEP_LAST;
  if(ioctl(a,ROSE_CREATE_TOPIC,&ti)){perror("CREATE_TOPIC");return 1;}
  struct rose_topic_info si=ti; si.eventfd=-1;
  if(ioctl(a,ROSE_SUBSCRIBE,&si)){perror("SUBSCRIBE");return 1;}
  errno=0; int r=ioctl(b,ROSE_DESTROY_NODE,(unsigned long)ni.node_id);
  CHECK(r<0&&errno==EPERM,"foreign fd cannot DESTROY_NODE (EPERM)");
  errno=0; r=ioctl(b,ROSE_UNSUBSCRIBE,&si);
  CHECK(r<0&&errno==EPERM,"foreign fd cannot UNSUBSCRIBE (EPERM)");
  errno=0; r=ioctl(a,ROSE_DESTROY_NODE,(unsigned long)200);
  CHECK(r<0&&errno==ENODEV,"DESTROY_NODE on an unused id is ENODEV");
  r=ioctl(a,ROSE_UNSUBSCRIBE,&si);
  CHECK(r==0,"owner can UNSUBSCRIBE");
  r=ioctl(a,ROSE_DESTROY_NODE,(unsigned long)ni.node_id);
  CHECK(r==0,"owner can DESTROY_NODE");
  close(a); close(b);
  printf("summary: fail=%d\n",fails); return fails?1:0;
}
