/* Shared CSI raw stream, preserving V4L2 buffer timestamps. No motor access. */
#include <errno.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t stopped;
static void stop(int sig) { (void)sig; stopped=1; }
static int xio(int fd, unsigned long req, void *arg) {
    int r; do {r=ioctl(fd,req,arg);} while(r<0 && errno==EINTR && !stopped); return r;
}
static int64_t mono(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t); return (int64_t)t.tv_sec*1000000000+t.tv_nsec; }
int main(int argc,char **argv) {
    if(argc!=2) return 2;
    double duration=atof(argv[1]); if(duration<=0 || duration>3600) return 2;
    signal(SIGTERM,stop); signal(SIGINT,stop);
    int fd=open("/dev/video0",O_RDWR|O_NONBLOCK), rc=1, streaming=0;
    void *maps[8]={0}; size_t sizes[8]={0}; unsigned count=0;
    uint8_t *luma=NULL;
    if(fd<0) {perror("open"); return 1;}
    enum v4l2_buf_type type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    struct v4l2_format fmt={.type=type};
    if(xio(fd,VIDIOC_G_FMT,&fmt)<0) {perror("get format"); goto done;}
    unsigned w=fmt.fmt.pix_mp.width,h=fmt.fmt.pix_mp.height,stride=fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if(fmt.fmt.pix_mp.pixelformat!=V4L2_PIX_FMT_UYVY || fmt.fmt.pix_mp.num_planes!=1 || stride<w*2) {fprintf(stderr,"Unsupported current format\n"); goto done;}
    struct v4l2_requestbuffers req={.count=4,.type=type,.memory=V4L2_MEMORY_MMAP};
    if(xio(fd,VIDIOC_REQBUFS,&req)<0 || req.count>8) {perror("request buffers"); goto done;}
    count=req.count; luma=malloc((size_t)w*h*2); if(!luma) goto done;
    for(unsigned i=0;i<count;i++) {
        struct v4l2_plane plane={0}; struct v4l2_buffer b={.type=type,.memory=V4L2_MEMORY_MMAP,.index=i,.length=1,.m.planes=&plane};
        if(xio(fd,VIDIOC_QUERYBUF,&b)<0) goto done;
        sizes[i]=plane.length; maps[i]=mmap(NULL,plane.length,PROT_READ|PROT_WRITE,MAP_SHARED,fd,plane.m.mem_offset);
        if(maps[i]==MAP_FAILED) {maps[i]=NULL; goto done;}
        if(xio(fd,VIDIOC_QBUF,&b)<0) goto done;
    }
    if(xio(fd,VIDIOC_STREAMON,&type)<0) {perror("stream on");goto done;} streaming=1;
    int64_t start=mono(); unsigned kept=0,seen=0;
    while(!stopped && (mono()-start)/1e9<duration) {
        struct pollfd p={.fd=fd,.events=POLLIN}; int pr=poll(&p,1,1000);
        if(pr<0 && errno==EINTR) continue;
        if(pr<=0) {fprintf(stderr,"Frame wait failed\n");goto done;}
        struct v4l2_plane plane={0}; struct v4l2_buffer b={.type=type,.memory=V4L2_MEMORY_MMAP,.length=1,.m.planes=&plane};
        if(xio(fd,VIDIOC_DQBUF,&b)<0) {if(errno==EAGAIN) continue; perror("dequeue");goto done;}
        int64_t at=mono();
        if(b.index>=count || plane.data_offset+stride*h>plane.bytesused || plane.bytesused>sizes[b.index]) {fprintf(stderr,"Invalid frame size\n"); goto done;}
        if(seen++>=20) {
            uint8_t *raw=(uint8_t*)maps[b.index]+plane.data_offset;
            for(unsigned y=0;y<h;y++) memcpy(luma+y*w*2,raw+y*stride,w*2);
            uint64_t ts=(uint64_t)b.timestamp.tv_sec*1000000000+(uint64_t)b.timestamp.tv_usec*1000;
            uint32_t header[8]={htonl(0x44555453),htonl(w*h*2),
                htonl(ts>>32),htonl(ts&0xffffffff),htonl((uint64_t)at>>32),htonl((uint64_t)at&0xffffffff),
                htonl(b.sequence),htonl(b.flags)};
            /* Return the ISP buffer before potentially blocking on a slow consumer. */
            if(xio(fd,VIDIOC_QBUF,&b)<0) goto done;
            if(fwrite(header,1,sizeof(header),stdout)!=sizeof(header) ||
               fwrite(luma,1,(size_t)w*h*2,stdout)!=(size_t)w*h*2 || fflush(stdout)) goto done;
            kept++;
            continue;
        }
        if(xio(fd,VIDIOC_QBUF,&b)<0) goto done;
    }
    rc=kept?0:1;
done:
    if(streaming) xio(fd,VIDIOC_STREAMOFF,&type);
    for(unsigned i=0;i<count;i++) if(maps[i]) munmap(maps[i],sizes[i]);

    free(luma); close(fd); return rc;
}
