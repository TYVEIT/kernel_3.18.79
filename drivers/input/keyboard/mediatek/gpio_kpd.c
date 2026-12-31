/*
 * gpio_kpd.c - GPIO EINT power key driver for MT6580
 *
 * The stock closed-source kernel enabled CONFIG_GPIO_KPD=y to handle the
 * "mediatek, gpio-kpd-eint" DTS node (gpio_kpd@17, EINT 17).  The ported
 * kernel only has the standard MTK matrix/PMIC keypad, so the board's power
 * key never generates KEY_POWER and cannot wake the screen.  This driver
 * binds that EINT, reports KEY_POWER and enables it as a wakeup source.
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

struct gpio_kpd {
	struct input_dev *input;
	int irq;
	int gpio;
};

static irqreturn_t gpio_kpd_irq(int irq, void *dev_id)
{
	struct gpio_kpd *kpd = dev_id;
	int pressed;

	if (gpio_is_valid(kpd->gpio))
		pressed = !gpio_get_value(kpd->gpio);
	else
		pressed = 1;

	input_report_key(kpd->input, KEY_POWER, pressed);
	input_sync(kpd->input);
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
	kpd->gpio = eint;
	kpd->irq = irq_of_parse_and_map(np, 0);
	if (!kpd->irq) {
		err = -EINVAL;
		goto err_free;
	}

	if (gpio_is_valid(kpd->gpio)) {
		err = gpio_request_one(kpd->gpio, GPIOF_IN, "gpio_kpd");
		if (err) {
			dev_warn(&pdev->dev, "gpio_kpd: gpio %d request failed (%d)\n",
				 kpd->gpio, err);
			kpd->gpio = -1;
		}
	} else {
		kpd->gpio = -1;
	}

	kpd->input = input_allocate_device();
	if (!kpd->input) {
		err = -ENOMEM;
		goto err_gpio;
	}
	kpd->input->name = "gpio_kpd";
	kpd->input->phys = "gpio_kpd/input0";
	kpd->input->dev.parent = &pdev->dev;
	set_bit(EV_KEY, kpd->input->evbit);
	set_bit(KEY_POWER, kpd->input->keybit);

	err = input_register_device(kpd->input);
	if (err)
		goto err_input;

	err = request_irq(kpd->irq, gpio_kpd_irq,
			  IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING |
			  IRQF_NO_SUSPEND, "gpio_kpd", kpd);
	if (err) {
		dev_err(&pdev->dev, "gpio_kpd: request_irq(%d) failed (%d)\n",
			kpd->irq, err);
		input_unregister_device(kpd->input);
		kpd->input = NULL;
		goto err_input;
	}

	device_init_wakeup(&pdev->dev, true);
	platform_set_drvdata(pdev, kpd);
	pr_info("gpio_kpd: power key on EINT/GPIO %d (irq %d)\n",
		kpd->gpio, kpd->irq);
	return 0;

err_input:
	if (kpd->input)
		input_free_device(kpd->input);
err_gpio:
	if (gpio_is_valid(kpd->gpio))
		gpio_free(kpd->gpio);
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
	input_unregister_device(kpd->input);
	if (gpio_is_valid(kpd->gpio))
		gpio_free(kpd->gpio);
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
	return platform_driver_register(&gpio_kpd_driver);
}

static void __exit gpio_kpd_exit(void)
{
	platform_driver_unregister(&gpio_kpd_driver);
}

module_init(gpio_kpd_init);
module_exit(gpio_kpd_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MT6580 GPIO EINT power key driver");
