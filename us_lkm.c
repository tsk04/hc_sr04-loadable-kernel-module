/**
 * @file us_lkm.c
 * kernel module to calculate distance values from the PRU program and send them to userspace. Also accepts calibration values from userspace
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/workqueue.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/gpio.h> 

#define SENSOR_COUNT   1
#define HISTORY_SIZE   16
#define DEFAULT_SPEED  2915u
#define POLL_MS 100

#define SHARED_MEMORY_ADDR 0x4A310000
#define SHARED_MEMORY_SIZE 0x3000

#define DEV_NAME "HC-SR04"
#define CLASS_NAME "Ultrasonic"

static DEFINE_SPINLOCK(data_lock); // spinlock to protect data

static struct class *dev_class;

static int major;  // major number assigned to device driver

static uint32_t c = 2915; // speed in us/m

// workqueue structs
static struct workqueue_struct *wq;
static struct work_struct work;

// struct to store data in top half
struct snapshot {
    uint32_t latest;
    uint32_t history[16];
    uint32_t index;
};

static struct snapshot snap[SENSOR_COUNT];

// arrays to store ultrasonic data
static uint32_t data_processed[SENSOR_COUNT];

static uint32_t last_seq = 0;

static struct timer_list poll_timer;
static bool polling = false;

// struct to store pru data
struct pru_data {
    uint32_t sensor_count;
    uint32_t latest[SENSOR_COUNT];
    uint32_t history[SENSOR_COUNT][HISTORY_SIZE];
    uint32_t index[SENSOR_COUNT];
    uint32_t sequence;
};

static void __iomem *shmem_virtual;
static struct pru_data __iomem *pru;
static uint32_t irq_num;

// function declarations
static ssize_t dev_read(struct file*, char __user*, size_t, loff_t*);
static ssize_t dev_write(struct file*, const char __user*, size_t, loff_t*);
static int dev_open(struct inode*, struct file*);
static int dev_release(struct inode*, struct file*);

static struct file_operations fops = {
  .read = dev_read,
  .write = dev_write,
  .open = dev_open,
  .release = dev_release,
  .llseek  = default_llseek, 
};


/** return the distance in cm based on TOF */ 
uint32_t calculate_dist(uint32_t tof){ return (tof * 100u) / (2u * READ_ONCE(c)); } 

/** Calculate the rolling average of the given array */
uint32_t calculate_rolling_avg(const uint32_t *data, uint32_t len){
    uint32_t i;
    uint32_t sum = 0;
    uint32_t count = 0;

    for (i = 0; i < len; i++){
        if (data[i] == 0) { continue; }
        sum += data[i];
        count += 1;
    }
    
    if (count == 0) { return 0; }
    return sum/count;
}

/**
 * Handles top half interrupt
 * The transfer of data from the PRU to the device driver should happen in the top half of the interrupt handler.
 */
static irqreturn_t uson_irq_handler(int irq, void *dev_id){
    uint32_t i, j, seq;
    spin_lock(&data_lock);

    // read the sequence of the PRU to ensure new data has been written. if none is written, cancel the interrupt
    seq = readl(&pru->sequence);
    if (seq == last_seq){
        spin_unlock(&data_lock);  // // PRU hasn't written new data, so remove lock
        return IRQ_NONE;
    }
    last_seq = seq; // update sequence

    // copy data over
    for (i = 0; i < SENSOR_COUNT; i++){
        snap[i].latest = readl(&pru->latest[i]);
        snap[i].index = readl(&pru->index[i]);
        for (j = 0; j < HISTORY_SIZE; j++){ snap[i].history[j] = readl(&pru->history[i][j]); }
    }

    spin_unlock(&data_lock);

    queue_work(wq, &work); // queue work for bottom half
    return IRQ_HANDLED;
}

/* Poll timer for when interrupts fail */
static void poll_timer_fn(struct timer_list *t)
{
    uint32_t i, j, seq;

    spin_lock(&data_lock);

    seq = readl(&pru->sequence);
    if (seq != last_seq) {
        last_seq = seq;

        for (i = 0; i < SENSOR_COUNT; i++) {
            snap[i].latest = readl(&pru->latest[i]);
            snap[i].index  = readl(&pru->index[i]);
            for (j = 0; j < HISTORY_SIZE; j++)
                snap[i].history[j] = readl(&pru->history[i][j]);
        }

        spin_unlock(&data_lock);
        queue_work(wq, &work);
    } else {
        spin_unlock(&data_lock);
    }

    /* re-arm the timer */
    mod_timer(&poll_timer, jiffies + msecs_to_jiffies(POLL_MS));
}

/**
 * Bottom half workqueue handler
 * Calculates the rolling average and distance from TOF values
 */
static void  uson_workqueue(struct work_struct *work){
    unsigned long flags;
    struct snapshot bottom_snap[SENSOR_COUNT];
    uint32_t i, average, dist;

    spin_lock_irqsave(&data_lock, flags);
    memcpy(bottom_snap, snap, sizeof(bottom_snap)); // copy data to local snapshot struct
    spin_unlock_irqrestore(&data_lock, flags);

    for (i = 0; i < SENSOR_COUNT; i++){
        average = calculate_rolling_avg(bottom_snap[i].history, HISTORY_SIZE);
        if (average == 0) { average = bottom_snap[i].latest; }
        dist = calculate_dist(average);

        spin_lock_irqsave(&data_lock, flags);
        data_processed[i] = dist; // copy data over to shared storage
        spin_unlock_irqrestore(&data_lock, flags);

        printk(KERN_INFO "uson_workqueue: Sensor %u | Distance = %u cm | Rolling Average = %u\n", i, dist, average); // print info
    }
}

/** Return the distance as a interpretable string */
static ssize_t dev_read(struct file *filep, char __user *buf, size_t count, loff_t *f_pos){
    
    char msg[128];
    int msg_len = 0;
    size_t copy_len;
    unsigned long flags;
    uint32_t temp[SENSOR_COUNT];
    uint32_t i;
    size_t remaining; // # of bytes that haven't been read

    spin_lock_irqsave(&data_lock, flags);
    for (i = 0; i < SENSOR_COUNT; i++){ temp[i] = data_processed[i]; }
    spin_unlock_irqrestore(&data_lock, flags);

    for (i = 0; i < SENSOR_COUNT && msg_len < (int) sizeof(msg) - 20; i++){
        msg_len += snprintf(msg + msg_len, sizeof(msg) - msg_len, "SENSOR %u: %u cm\n", i, temp[i]);
    }

    // check message actually wrote
    if (msg_len <= 0) { 
        printk(KERN_ERR "dev_read: nothing written\n");
        return -EINVAL;
    }

    if (*f_pos > 0 && *f_pos >= (loff_t)msg_len) { return 0; } // return 0 if end of message

    remaining = msg_len - *f_pos; // # of bytes that haven't been read
    copy_len = min(remaining, count); // clamp to max buffer size

    if (copy_to_user(buf, msg + *f_pos, copy_len)) {
        printk(KERN_ERR "dev_read: copy to user failed\n");
        return -EFAULT;
    }

    *f_pos += copy_len;
    printk(KERN_INFO "read successful\n");
    return copy_len;
}

/** Adjust the value of c based on calibration */
static ssize_t dev_write(struct file *filep, const char __user *buf, size_t count, loff_t *f_pos){
    char msg[32] = {0};
    uint32_t temp_speed;

    if (count >= sizeof(msg)) { return -EINVAL; } // return error if sent message is bigger than buffer
    if (copy_from_user(msg, buf, count) != 0) { return -EFAULT; } // return error if string can't be brought into kernel buffer

    // try to convert kstr to parsable speed
    if(kstrtouint(msg, 10, &temp_speed) == 0 && temp_speed > 0){
        spin_lock(&data_lock);
        c = temp_speed; // update speed
        spin_unlock(&data_lock);
    } else {
        printk(KERN_ERR "dev_write: kstrtouint unsuccessful\n");
        return -EINVAL;
    }

    return count;
}

/** Device open function */
static int dev_open(struct inode *inode, struct file *filp){
    printk("device opened\n");
    return 0;
}

/** Device release function */
static int dev_release(struct inode *inode, struct file *filp){
    printk("device released\n");
    return 0;
}

/** Attempt to find the irq number of the pru interrupt using the device tree */
static int find_irq_num(void){
    struct device_node *node;
    int irq;

    node = of_find_compatible_node(NULL, NULL, "ti,pruss-intc"); // try standard DT path
    if (!node) { node = of_find_compatible_node(NULL, NULL, "ti,am3356-pruss-intc"); } // try alternate compatilble string
    if (!node) {
        printk(KERN_WARNING "dev_init: IRQ DT not found\n");
        return 0; // return if failed
    }

    irq = of_irq_get(node, 0); // get irq number of the 0th entry
    of_node_put(node);

    if (irq <= 0) {
        printk(KERN_WARNING "dev_init: IRQ number <0 o\n");
        return 0; // return if failed
    }

    printk(KERN_INFO "IRQ mapped to %d\n", irq);
    return irq;
}

/** Initialize the device driver */
static int __init dev_init(void){
    uint32_t i;
    
    INIT_WORK(&work, uson_workqueue);

    // register device
    major = register_chrdev(0, DEV_NAME, &fops);
    if (major < 0){
        printk(KERN_ERR "Registering the character device failed with %d\n", major);
        return major;
    }
    
    // create class
    dev_class = class_create(THIS_MODULE, CLASS_NAME);
    if (IS_ERR(dev_class)){
        int err = PTR_ERR(dev_class);
        printk(KERN_ERR "class_create error: %d\n", err);
        unregister_chrdev(major, DEV_NAME);
        return err;
    }

    // create device for class
    if (IS_ERR(device_create(dev_class, NULL, MKDEV(major, 0), NULL, DEV_NAME))){
        printk(KERN_ERR "device_create error");
        class_destroy(dev_class);
        unregister_chrdev(major, DEV_NAME);
        return -1;
    }
    
    // map shared memory
    shmem_virtual = ioremap(SHARED_MEMORY_ADDR, SHARED_MEMORY_SIZE);
    if (!shmem_virtual){
        printk("Failed to remap shared RAM\n");
        device_destroy(dev_class, MKDEV(major,0));
        class_destroy(dev_class);
        unregister_chrdev(major, DEV_NAME);
        return -ENOMEM;
    }
    pru = (struct pru_data __iomem *) shmem_virtual;

    // create workqueue
    wq = alloc_workqueue("ultrasonic_wq", WQ_UNBOUND, 0);
    if (!wq) {
        printk(KERN_ERR "ultrasonic: failed to create workqueue\n");
        iounmap(shmem_virtual);
        device_destroy(dev_class, MKDEV(major, 0));
        class_destroy(dev_class);
        unregister_chrdev(major, DEV_NAME);
        return -ENOMEM;
    }

    irq_num = find_irq_num();

    // request the irq for top half
    if (irq_num > 0 && request_irq(irq_num, uson_irq_handler, IRQF_SHARED, DEV_NAME, (void *)(uson_irq_handler)) == 0) { printk(KERN_INFO "ultrasonic: using IRQ %d\n", irq_num); }
    else{
        printk(KERN_INFO "ultrasonic: IRQ failed or unavailable, using polling fallback.\n");
        timer_setup(&poll_timer, poll_timer_fn, 0);
        mod_timer(&poll_timer, jiffies + msecs_to_jiffies(POLL_MS));
        polling = true;
    }

    for (i = 0; i < SENSOR_COUNT; i++){ data_processed[i] = 0; }

    printk(KERN_INFO "device loaded :)\n");
    return 0;
}

/** Release all resources and clear all memory, etc */
static void dev_exit(void){
    if (polling) { del_timer_sync(&poll_timer); }
    else { free_irq(irq_num, (void *)uson_irq_handler); }
    
    iounmap(shmem_virtual);
    // unregister device 
    if (wq){
        flush_workqueue(wq);
        destroy_workqueue(wq);
    }

    
    // undo/remove/free everything
    device_destroy(dev_class, MKDEV(major, 0));
    class_destroy(dev_class);
    unregister_chrdev(major, DEV_NAME);


    printk(KERN_INFO "device unloaded\n");
    
}

module_init(dev_init);
module_exit(dev_exit);
MODULE_LICENSE("GPL");