// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
// Floor: the cheapest plain-socket transfer of the same bytes.
// rawnet udp|tcp pub <dst_ip> <size> <hz> <count> <out.csv>
// rawnet udp|tcp sub <bind_ip> <count> <out.csv>
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>
#include <poll.h>
#include <netinet/udp.h>
#ifndef UDP_SEGMENT
#define UDP_SEGMENT 103
#endif
#ifndef UDP_GRO
#define UDP_GRO 104
#endif
#define GSEG 40   /* segments per GSO send: 40*(24+1400) < 64K */
#define PORT 9900
#define CHUNK 1400
#define BATCH 64
struct hdr { uint32_t seq; uint32_t total; uint32_t off; uint32_t len; uint64_t t0; };
static uint64_t mono_ns(void){ struct timespec ts; clock_gettime(CLOCK_MONOTONIC,&ts); return (uint64_t)ts.tv_sec*1000000000ull+ts.tv_nsec; }
static void sleep_until(uint64_t t){ uint64_t n=mono_ns(); if(t>n){ struct timespec ts={ (t-n)/1000000000ull,(t-n)%1000000000ull}; nanosleep(&ts,0);} }
int main(int argc,char**argv){
  if(argc<6) return 2;
  int tcp=!strcmp(argv[1],"tcp"); int gso=!strcmp(argv[1],"udpgso"); int is_pub=!strcmp(argv[2],"pub");
  struct sockaddr_in a={0}; a.sin_family=AF_INET; a.sin_port=htons(PORT); inet_pton(AF_INET,argv[3],&a.sin_addr);
  if(is_pub){
    uint32_t size=strtoul(argv[4],0,10); double hz=atof(argv[5]); int count=atoi(argv[6]); const char*out=argv[7];
    uint8_t*buf=malloc(size); memset(buf,0x5a,size);
    uint64_t*t0s=calloc(count,8),*durs=calloc(count,8);
    int s=socket(AF_INET,tcp?SOCK_STREAM:SOCK_DGRAM,0);
    if(tcp){ int one=1; setsockopt(s,IPPROTO_TCP,TCP_NODELAY,&one,sizeof one);
      for(int i=0;i<100&&connect(s,(struct sockaddr*)&a,sizeof a)<0;i++) usleep(100000);
    } else connect(s,(struct sockaddr*)&a,sizeof a);
    if(gso){ int g=sizeof(struct hdr)+CHUNK; if(setsockopt(s,IPPROTO_UDP,UDP_SEGMENT,&g,sizeof g)<0){perror("UDP_SEGMENT");return 1;} }
    sleep(1);
    uint64_t period=(uint64_t)(1e9/hz),next=mono_ns();
    static struct hdr hs[BATCH]; static struct iovec iov[BATCH][2]; static struct mmsghdr mm[BATCH];
    for(int i=0;i<count;i++){
      uint64_t t0=mono_ns();
      if(tcp){
        struct hdr h={i,size,0,size,t0}; struct iovec v[2]={{&h,sizeof h},{buf,size}};
        size_t left=sizeof h+size; int vi=0;
        while(left){ ssize_t n=writev(s,v+vi,2-vi); if(n<0){perror("writev");return 1;} left-=n;
          while(n>0&&vi<2){ if((size_t)n>=v[vi].iov_len){n-=v[vi].iov_len;vi++;} else {v[vi].iov_base=(char*)v[vi].iov_base+n;v[vi].iov_len-=n;n=0;} } }
      } else if(gso){
        static struct hdr gh[GSEG]; static struct iovec gv[GSEG*2]; uint32_t off=0;
        while(off<size){ int k=0;
          for(;k<GSEG&&off<size;k++){ uint32_t l=size-off>CHUNK?CHUNK:size-off;
            gh[k]=(struct hdr){i,size,off,l,t0}; gv[2*k]=(struct iovec){&gh[k],sizeof(struct hdr)}; gv[2*k+1]=(struct iovec){buf+off,l}; off+=l; }
          struct msghdr m={0}; m.msg_iov=gv; m.msg_iovlen=2*k;
          if(sendmsg(s,&m,0)<0){perror("sendmsg gso");return 1;} }
      } else {
        uint32_t off=0;
        while(off<size){ int k=0;
          for(;k<BATCH&&off<size;k++){ uint32_t l=size-off>CHUNK?CHUNK:size-off;
            hs[k]=(struct hdr){i,size,off,l,t0}; iov[k][0]=(struct iovec){&hs[k],sizeof(struct hdr)}; iov[k][1]=(struct iovec){buf+off,l};
            memset(&mm[k],0,sizeof mm[k]); mm[k].msg_hdr.msg_iov=iov[k]; mm[k].msg_hdr.msg_iovlen=2; off+=l; }
          int sent=0; while(sent<k){ int n=sendmmsg(s,mm+sent,k-sent,0); if(n<0){perror("sendmmsg");return 1;} sent+=n; } }
      }
      uint64_t t1=mono_ns(); t0s[i]=t0; durs[i]=t1-t0;
      next+=period; if(next<mono_ns()) next=mono_ns(); sleep_until(next);
    }
    sleep(1);
    FILE*f=fopen(out,"w"); fprintf(f,"seq,t0_ns,pub_ns\n"); for(int i=0;i<count;i++) fprintf(f,"%d,%lu,%lu\n",i,t0s[i],durs[i]); fclose(f);
    return 0;
  }
  int count=atoi(argv[4]); const char*out=argv[5];
  int*seqs=calloc(count,4); uint64_t*lats=calloc(count,8); int got=0;
  size_t cap=64u<<20; uint8_t*dst=malloc(cap); memset(dst,0,cap);
  int s=socket(AF_INET,tcp?SOCK_STREAM:SOCK_DGRAM,0); int one=1; setsockopt(s,SOL_SOCKET,SO_REUSEADDR,&one,sizeof one);
  if(bind(s,(struct sockaddr*)&a,sizeof a)<0){perror("bind");return 1;}
  uint64_t last=0;
  if(tcp){ listen(s,1); int c=accept(s,0,0); setsockopt(c,IPPROTO_TCP,TCP_NODELAY,&one,sizeof one);
    while(got<count){ struct hdr h; size_t r=0; ssize_t n;
      while(r<sizeof h){ n=read(c,(char*)&h+r,sizeof h-r); if(n<=0) goto done; r+=n; }
      r=0; while(r<h.total){ n=read(c,dst+r,h.total-r); if(n<=0) goto done; r+=n; }
      seqs[got]=h.seq; lats[got]=mono_ns()-h.t0; got++; }
  } else if(gso){
    if(setsockopt(s,IPPROTO_UDP,UDP_GRO,&one,sizeof one)<0){perror("UDP_GRO");return 1;}
    static uint8_t rb[70000]; char cb[64]; uint32_t cur=~0u,have=0; const int seg=sizeof(struct hdr)+CHUNK;
    while(got<count){
      struct pollfd p={s,POLLIN,0}; if(poll(&p,1,4000)<=0){ if(last) break; else continue; }
      for(;;){ struct iovec v={rb,sizeof rb}; struct msghdr m={0}; m.msg_iov=&v; m.msg_iovlen=1; m.msg_control=cb; m.msg_controllen=sizeof cb;
        ssize_t n=recvmsg(s,&m,MSG_DONTWAIT); if(n<=0) break;
        for(ssize_t o=0;o<n;o+=seg){ struct hdr*h=(struct hdr*)(rb+o);
          if(h->seq!=cur){ cur=h->seq; have=0; }
          memcpy(dst+h->off,rb+o+sizeof(struct hdr),h->len); have+=h->len;
          if(have>=h->total){ seqs[got]=h->seq; lats[got]=mono_ns()-h->t0; got++; last=mono_ns(); cur=~0u; if(got>=count) goto done; } } }
    }
  } else {
    static struct hdr hs[BATCH]; static struct iovec iov[BATCH][2]; static struct mmsghdr mm[BATCH];
    uint32_t cur=~0u,have=0,expect=0;
    while(got<count){
      struct pollfd p={s,POLLIN,0}; if(poll(&p,1,4000)<=0){ if(last) break; else continue; }
      for(int k=0;k<BATCH;k++){ iov[k][0]=(struct iovec){&hs[k],sizeof(struct hdr)}; iov[k][1]=(struct iovec){dst+expect+(size_t)k*CHUNK,CHUNK};
        memset(&mm[k],0,sizeof mm[k]); mm[k].msg_hdr.msg_iov=iov[k]; mm[k].msg_hdr.msg_iovlen=2; }
      int n=recvmmsg(s,mm,BATCH,MSG_DONTWAIT,0); if(n<=0) continue;
      for(int k=0;k<n;k++){ struct hdr*h=&hs[k];
        if(h->seq!=cur){ cur=h->seq; have=0; }
        uint8_t*at=iov[k][1].iov_base; if(at!=dst+h->off) memmove(dst+h->off,at,h->len);
        have+=h->len; expect=h->off+h->len;
        if(have>=h->total){ seqs[got]=h->seq; lats[got]=mono_ns()-h->t0; got++; last=mono_ns(); expect=0; cur=~0u; if(got>=count) break; } }
    }
  }
done:;
  FILE*f=fopen(out,"w"); fprintf(f,"seq,lat_ns\n"); for(int i=0;i<got;i++) fprintf(f,"%d,%lu\n",seqs[i],lats[i]); fclose(f);
  return 0;
}
