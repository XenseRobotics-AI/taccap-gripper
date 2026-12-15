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
/* The two readers keep dequeuing while waiting for the common monotonic
 * boundary. Once qualified, no dropped frame can reset the window. */
struct gate {
    unsigned count, errors, stable, seq;
    long long last, start, max_gap;
    int ready, valid;
};
static int observe(struct gate *g, unsigned seq, long long stamp, int valid) {
    long long gap=stamp-g->last;
    int adjacent=g->valid && seq==g->seq+1 && gap>=16000000 && gap<=50000000;
    if(g->valid && valid && gap>g->max_gap) g->max_gap=gap;
    if(!valid || (g->valid && !adjacent)) ++g->errors;
    g->stable=valid && adjacent ? g->stable+1 : 0;
    ++g->count;
    g->seq=seq;
    g->last=stamp;
    g->valid=valid;
    if(g->ready && (!valid || !adjacent)) return -1;
    if(!g->ready && g->stable>=30) {
        g->ready=1;
        return 1;
    }
    return 0;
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
    setvbuf(stdout,NULL,_IOLBF,0);
    puts("seq,mono_ns,deque_ns,bytes,flags,error");
    checked(VIDIOC_STREAMON,&t);
    long long end=mono()+atoll(argv[2])*1000000000LL;
    const char *ready=getenv("TCGU_FRAME_READY"), *go=getenv("TCGU_FRAME_GO");
    const char *warm=getenv("TCGU_FRAME_WARM");
    struct gate gate={0};
    long long timeout=mono()+7000000000LL;
    FILE *log=NULL;
    if(ready){
        if(!go || !warm || !(log=fopen(warm,"wx")))return 13;
        fprintf(log,"seq,mono_ns,deque_ns,bytes,flags,error\n");
        setvbuf(log,NULL,_IOLBF,0);
    }
    struct pollfd p={.fd=fd,.events=POLLIN};
    do{
        if(poll(&p,1,2000)<=0)return 6;
        struct v4l2_buffer b={.type=t,.memory=rb.memory};
        checked(VIDIOC_DQBUF,&b);
        long long stamp=b.timestamp.tv_sec*1000000000LL+b.timestamp.tv_usec*1000LL;
        long long deque=mono();
        if(ready){
            if(b.index>=rb.count || b.bytesused>size[b.index])return 8;
            if(gate.ready && !gate.start){
                FILE *signal=fopen(go,"r");
                if(signal){
                    if(fscanf(signal,"%lld",&gate.start)!=1 || gate.start<=gate.last)return 14;
                    fclose(signal);
                    end=gate.start+atoll(argv[2])*1000000000LL;
                }else if(errno!=ENOENT)return 14;
            }
            if(gate.start && stamp>=end)break;
            int valid=stamp>0 && b.bytesused && !(b.flags&V4L2_BUF_FLAG_ERROR)
                && (b.flags&V4L2_BUF_FLAG_TIMESTAMP_MASK)==V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
            int state=observe(&gate,b.sequence,stamp,valid);
            int warming=!gate.start || stamp<gate.start;
            if(warming || state<0){
                fprintf(log,"%u,%lld,%lld,%u,%u,%d\n",b.sequence,stamp,deque,b.bytesused,b.flags,!valid);
                if(ferror(log))return 13;
            }
            if(state<0)return 15;
            if(state==1){
                FILE *marker=fopen(ready,"wx");
                if(!marker)return 13;
                fprintf(marker,"%u %u %u %lld\n",gate.count,gate.errors,gate.stable,gate.max_gap);
                if(fclose(marker))return 13;
            }
            if(warming){
                if(deque>timeout)return 16;
                checked(VIDIOC_QBUF,&b);
                continue;
            }
        }
        printf("%u,%lld,%lld,%u,%u,%d\n",b.sequence,stamp,deque,b.bytesused,b.flags,!!(b.flags&V4L2_BUF_FLAG_ERROR));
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
    }while(ready ? (!gate.start || mono()<end+2000000000LL) : mono()<end);
    if(log && fclose(log))return 13;
    checked(VIDIOC_STREAMOFF,&t);
    close(fd);
    return fflush(stdout) || ferror(stdout) ? 12 : 0;
}
