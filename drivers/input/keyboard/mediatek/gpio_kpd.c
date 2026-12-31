/*
 * gpio_kpd.c - GPIO EINT power key driver for MT6580
 *
 * The stock closed-source kernel enabled CONFIG_GPIO_KPD=y to handle the
 * "mediatek, gpio-kpd-eint" DTS node (gpio_kpd@17, EINT 17).  The ported
 * kernel only has the standard MTK matrix/PMIC keypad, so the board's power
 * key never generates KEY_POWER and cannot wake the screen.  This driver
 * binds that EINT, reports KEY_POWER with a short pulse and enables it as a
 * wakeup source.
 *
 * Do not call gpio_request()/gpio_direction_input() on the EINT pin: on
 * MT6580 that would switch the pinmux away from EINT mode and stop the
 * wakeup interrupt from firing.  We only read the GPIO data register.
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/input.h>
#include <linux/slab.h>
#include <linux/timer.h>

#define GPIO_KPD_PULSE_MS	80

struct gpio_kpd {
	struct input_dev *input;
	int irq;
	int gpio;
	struct timer_list release_timer;
	bool pressed;
};

static void gpio_kpd_release(unsigned long data)
{
	struct gpio_kpd *kpd = (struct gpio_kpd *)data;

	kpd->pressed = false;
	input_report_key(kpd->input, KEY_POWER, 0);
	input_sync(kpd->input);
}

static irqreturn_t gpio_kpd_irq(int irq, void *dev_id)
{
	struct gpio_kpd *kpd = dev_id;
	bool pressed;

	if (gpio_is_valid(kpd->gpio))
		pressed = !gpio_get_value(kpd->gpio);
	else
		pressed = true;

	if (pressed && !kpd->pressed) {
		kpd->pressed = true;
		input_report_key(kpd->input, KEY_POWER, 1);
		input_sync(kpd->input);
		mod_timer(&kpd->release_timer,
			  jiffies + msecs_to_jiffies(GPIO_KPD_PULSE_MS));
	} else if (!pressed && kpd->pressed) {
		del_timer(&kpd->release_timer);
		gpio_kpd_release((unsigned long)kpd);
	}
	return IRQ_HANDLED;
}

static int gpio_kpd_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct gpio_kpd *kpd;
	u32 eint = 17;
	int err;

	if (!np)
		return -ENODEV;

	kpd = kzalloc(sizeof(*kpd), GFP_KERNEL);
	if (!kpd)
		return -ENOMEM;

	/* The first cell of "interrupts" is the MTK EINT/GPIO number. */
	of_property_read_u32_index(np, "interrupts", 0, &eint);
	kpd->gpio = gpio_is_valid(eint) ? (int)eint : -1;
	kpd->irq = irq_of_parse_and_map(np, 0);
	if (!kpd->irq) {
		err = -EINVAL;
		goto err_free;
	}

	kpd->input = input_allocate_device();
	if (!kpd->input) {
		err = -ENOMEM;
		goto err_irq;
	}
	kpd->input->name = "gpio_kpd";
	kpd->input->phys = "gpio_kpd/input0";
	kpd->input->dev.parent = &pdev->dev;
	set_bit(EV_KEY, kpd->input->evbit);
	set_bit(KEY_POWER, kpd->input->keybit);

	err = input_register_device(kpd->input);
	if (err)
		goto err_input;

	setup_timer(&kpd->release_timer, gpio_kpd_release, (unsigned long)kpd);
	err = request_irq(kpd->irq, gpio_kpd_irq,
			  IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING |
			  IRQF_NO_SUSPEND, "gpio_kpd", kpd);
	if (err) {
		dev_err(&pdev->dev, "gpio_kpd: request_irq(%d) failed (%d)\n",
			kpd->irq, err);
		del_timer_sync(&kpd->release_timer);
		input_unregister_device(kpd->input);
		kpd->input = NULL;
		goto err_input;
	}

	device_init_wakeup(&pdev->dev, true);
	platform_set_drvdata(pdev, kpd);
	pr_info("gpio_kpd: power key on EINT/GPIO %d (irq %d, initial=%d)\n",
		kpd->gpio, kpd->irq,
		gpio_is_valid(kpd->gpio) ? gpio_get_value(kpd->gpio) : -1);
	return 0;

err_input:
	if (kpd->input)
		input_free_device(kpd->input);
err_irq:
	irq_dispose_mapping(kpd->irq);
err_free:
	kfree(kpd);
	return err;
}

static int gpio_kpd_remove(struct platform_device *pdev)
{
	struct gpio_kpd *kpd = platform_get_drvdata(pdev);

	device_init_wakeup(&pdev->dev, false);
	free_irq(kpd->irq, kpd);
	del_timer_sync(&kpd->release_timer);
	input_unregister_device(kpd->input);
	irq_dispose_mapping(kpd->irq);
	kfree(kpd);
	return 0;
}

#ifdef CONFIG_PM
static int gpio_kpd_suspend(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct gpio_kpd *kpd = platform_get_drvdata(pdev);

	if (device_may_wakeup(dev))
		enable_irq_wake(kpd->irq);
	return 0;
}

static int gpio_kpd_resume(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct gpio_kpd *kpd = platform_get_drvdata(pdev);

	if (device_may_wakeup(dev))
		disable_irq_wake(kpd->irq);
	return 0;
}

static const struct dev_pm_ops gpio_kpd_pm_ops = {
	.suspend = gpio_kpd_suspend,
	.resume = gpio_kpd_resume,
};
#define GPIO_KPD_PM_OPS (&gpio_kpd_pm_ops)
#else
#define GPIO_KPD_PM_OPS NULL
#endif

static const struct of_device_id gpio_kpd_of_match[] = {
	{ .compatible = "mediatek, gpio-kpd-eint", },
	{ }
};
MODULE_DEVICE_TABLE(of, gpio_kpd_of_match);

static struct platform_driver gpio_kpd_driver = {
	.probe = gpio_kpd_probe,
	.remove = gpio_kpd_remove,
	.driver = {
		.name = "gpio_kpd",
		.owner = THIS_MODULE,
		.of_match_table = gpio_kpd_of_match,
		.pm = GPIO_KPD_PM_OPS,
	},
};

static int __init gpio_kpd_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&gpio_kpd_driver);
	if (ret)
		return ret;

	/* gpio_kpd@17 is a child of the eintc interrupt controller, not of
	 * simple-bus, so the kernel never creates a platform_device for it
	 * automatically.  Create one explicitly so gpio_kpd_probe() runs. */
	np = of_find_compatible_node(NULL, NULL, "mediatek, gpio-kpd-eint");
	if (np) {
		if (!of_platform_device_create(np, "gpio_kpd", NULL))
			pr_err("gpio_kpd: failed to create platform device\n");
		of_node_put(np);
	} else {
		pr_err("gpio_kpd: no gpio-kpd-eint node in DTS\n");
	}
	return 0;
}

static void __exit gpio_kpd_exit(void)
{
	platform_driver_unregister(&gpio_kpd_driver);
}

module_init(gpio_kpd_init);
module_exit(gpio_kpd_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MT6580 GPIO EINT power key driver");
