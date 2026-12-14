/* V4L2 capture for the native IMU bench. Optional fourth argument is a
 * new image directory. Record driver time before doing any file I/O. */
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
static int fd;
static long long mono(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return t.tv_sec*1000000000LL+t.tv_nsec;
}
static void checked(unsigned long code,void* data){
    int rc;
    do {rc=ioctl(fd,code,data);} while(rc<0&&errno==EINTR);
    if(rc<0){perror(code==VIDIOC_STREAMON?"VIDIOC_STREAMON":"v4l2 ioctl");exit(1);}
}
int main(int argc,char **argv){
    if(argc!=4 && argc!=5) return 1;
    fd=open(argv[1],O_RDWR|O_NONBLOCK|O_CLOEXEC);
    if(fd<0){perror("open");return 2;}
    int t=V4L2_BUF_TYPE_VIDEO_CAPTURE;
    struct v4l2_format fmt={.type=t};
    checked(VIDIOC_G_FMT,&fmt);
    int low=atoi(argv[3])==480;
    fmt.fmt.pix.width=low?640:1920;
    fmt.fmt.pix.height=low?480:1080;
    fmt.fmt.pix.pixelformat=V4L2_PIX_FMT_MJPEG;
    checked(VIDIOC_S_FMT,&fmt);
    struct v4l2_streamparm sp={.type=t};
    checked(VIDIOC_G_PARM,&sp);
    struct v4l2_fract f=sp.parm.capture.timeperframe;
    fprintf(stderr,"%s %u x %u fps %u/%u\n",argv[1],fmt.fmt.pix.width,fmt.fmt.pix.height,f.denominator,f.numerator);
    if(fmt.fmt.pix.width!=(low?640U:1920U) || fmt.fmt.pix.height!=(low?480U:1080U) || fmt.fmt.pix.pixelformat!=V4L2_PIX_FMT_MJPEG || f.denominator!=30*f.numerator)return 3;
    struct v4l2_requestbuffers rb={.count=6,.type=t,.memory=V4L2_MEMORY_MMAP};
    checked(VIDIOC_REQBUFS,&rb);
    if(rb.count<2 || rb.count>32 || !f.numerator) return 4;
    void *buffer[32];
    size_t size[32];
    for(unsigned i=0;i<rb.count;i++){
        struct v4l2_buffer b={.type=t,.memory=rb.memory,.index=i};
        checked(VIDIOC_QUERYBUF,&b);
        size[i]=b.length;
        buffer[i]=mmap(NULL,b.length,PROT_READ|PROT_WRITE,MAP_SHARED,fd,b.m.offset);
        if(buffer[i]==MAP_FAILED)return 5;
        checked(VIDIOC_QBUF,&b);
    }
    puts("seq,mono_ns,deque_ns,bytes,flags,error");
    checked(VIDIOC_STREAMON,&t);
    long long end=mono()+atoll(argv[2])*1000000000LL;
    struct pollfd p={.fd=fd,.events=POLLIN};
    do{
        if(poll(&p,1,2000)<=0)return 6;
        struct v4l2_buffer b={.type=t,.memory=rb.memory};
        checked(VIDIOC_DQBUF,&b);
        long long stamp=b.timestamp.tv_sec*1000000000LL+b.timestamp.tv_usec*1000LL;
        printf("%u,%lld,%lld,%u,%u,%d\n",b.sequence,stamp,mono(),b.bytesused,b.flags,!!(b.flags&V4L2_BUF_FLAG_ERROR));
        if((b.flags&V4L2_BUF_FLAG_TIMESTAMP_MASK)!=V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)return 7;
        if(b.index>=rb.count || !b.bytesused || b.bytesused>size[b.index] ||
           (b.flags&V4L2_BUF_FLAG_ERROR))return 8;
        if(argc==5){
            char path[4096];
            int n=snprintf(path,sizeof(path),"%s/%u.jpg",argv[4],b.sequence);
            if(n<0 || (size_t)n>=sizeof(path))return 9;
            FILE *file=fopen(path,"wbx");
            if(!file)return 10;
            size_t written=fwrite(buffer[b.index],1,b.bytesused,file);
            if(fclose(file)!=0 || written!=b.bytesused)return 11;
        }
        checked(VIDIOC_QBUF,&b);
    }while(mono()<end);
    checked(VIDIOC_STREAMOFF,&t);
    close(fd);
    return fflush(stdout) || ferror(stdout) ? 12 : 0;
}
